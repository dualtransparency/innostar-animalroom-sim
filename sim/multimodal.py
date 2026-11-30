"""Registered RGB/depth/synthetic LWIR and explicit simulator-ground-truth labels."""
import math
import numpy as np
import mujoco
from PIL import Image, ImageDraw
from .camera_views import CameraViews, _restore_glfw_context, colorize_depth

def project(points,camera_position,camera_rotation,width,height,fovy):
    local=(np.asarray(points)-camera_position)@camera_rotation
    z=-local[:,2];f=height/(2*math.tan(math.radians(fovy)/2))
    pixels=np.column_stack((width/2+f*local[:,0]/np.maximum(z,1e-8),
                            height/2-f*local[:,1]/np.maximum(z,1e-8)))
    return pixels,z

def thermal_colors(values,low=18.,high=40.):
    lut=np.array([[6,4,20],[58,14,91],[135,30,103],[210,69,54],[252,155,37],[252,246,194]],float)
    t=np.clip((values-low)/(high-low),0,1)*(len(lut)-1);idx=np.minimum(t.astype(int),len(lut)-2)
    colors=lut[idx]*(1-(t-idx)[...,None])+lut[idx+1]*(t-idx)[...,None]
    return colors.astype(np.uint8)

class MultiModalSensors(CameraViews):
    def __init__(self,model,scene,thermal=None,seed=20260923,**kwargs):
        super().__init__(model,**kwargs)
        self.scene=scene;self.thermal=dict(thermal or {});self.rng=np.random.default_rng(seed)
        self.animals=scene.get('animal_instances',[]);self.body_ids=[model.body(a['id']).id for a in self.animals]
        owner_by_body={b:i for i,b in enumerate(self.body_ids)}
        self.owner=np.array([owner_by_body.get(int(b),-1) for b in model.geom_bodyid])
        ambient=self.thermal.get('ambient_c',22.)
        self.surface=np.full(model.ngeom,ambient);self.emissivity=np.full(model.ngeom,.9)
        parts={p['id']:p for p in scene.get('parts',[]) if p.get('category')=='animal'}
        for gid in range(model.ngeom):
            part=parts.get(model.geom(gid).name)
            if part:
                exposed=part['material'] in ('animal_face','animal_ear','animal_eye','animal_eye_glint')
                self.surface[gid]=self.thermal.get('exposed_surface_c',35.) if exposed else self.thermal.get('fur_surface_c',32.)
                self.emissivity[gid]=self.thermal.get('animal_emissivity',.97)
            elif 'steel' in (model.geom(gid).name or '') or 'tray' in (model.geom(gid).name or ''):
                self.emissivity[gid]=.2
        self.night=False
        self.day_light=[model.light_ambient.copy(),model.light_diffuse.copy(),model.light_specular.copy()]
        self.day_head=[model.vis.headlight.ambient.copy(),model.vis.headlight.diffuse.copy(),model.vis.headlight.specular.copy()]

    def set_night(self,night):
        if self.night==night:return
        self.night=bool(night);factor=.025 if night else 1.
        for field,original in zip(['ambient','diffuse','specular'],self.day_light):getattr(self.model,'light_'+field)[:]=original*factor
        for field,original in zip(['ambient','diffuse','specular'],self.day_head):getattr(self.model.vis.headlight,field)[:]=original*factor

    def capture_modalities(self,model,data):
        rgb,depth=self.capture(model,data)
        with _restore_glfw_context():
            try:
                self._renderer.enable_segmentation_rendering()
                segmentation=self._renderer.render().copy()
            finally:self._renderer.disable_segmentation_rendering()
        gid=segmentation[:,:,0];valid=(segmentation[:,:,1]==int(mujoco.mjtObj.mjOBJ_GEOM))&(gid>=0)&(gid<model.ngeom)
        ids=np.clip(gid,0,model.ngeom-1)
        owners=np.where(valid,self.owner[ids],-1)
        ambient=self.thermal.get('ambient_c',22.)
        temperature=self.surface[ids];epsilon=self.emissivity[ids]
        # Grey-body radiance approximation; values are configured test surfaces,
        # NOT measured/core body temperatures, not a calibrated IR instrument.
        apparent=(epsilon*(temperature+273.15)**4+(1-epsilon)*(ambient+273.15)**4)**.25-273.15
        apparent+=self.rng.normal(0,self.thermal.get('noise_std_c',.06),apparent.shape)
        apparent=np.where(valid,apparent,np.nan).astype(np.float32)
        low,high=self.thermal.get('display_range_c',[18.,40.])
        ir=thermal_colors(np.nan_to_num(apparent,nan=low),low,high);ir[~valid]=0
        annotated,labels=self.annotate(rgb,depth,owners,model,data)
        return dict(rgb=rgb,rgb_annotated=annotated,depth_m=depth,depth_color=colorize_depth(depth,self.near,self.far),
                    thermal_color=ir,thermal_apparent_c=apparent,annotations=labels,
                    thermal_metadata={'source':'synthetic grey-body surface radiance proxy','not_body_temperature':True,
                      'not_zed_feature':True,'registered_camera':'thermal_proxy','surface_parameters':self.thermal},
                    segmentation=segmentation)

    def annotate(self,rgb,depth,owners,model,data):
        cam=model.camera(self.camera).id;rotation=data.cam_xmat[cam].reshape(3,3)
        image=Image.fromarray(rgb);draw=ImageDraw.Draw(image);labels=[]
        for index in np.unique(owners):
            if index<0:continue
            yy,xx=np.where(owners==index)
            if len(xx)<12:continue
            animal=self.animals[index];body=self.body_ids[index]
            names=list(animal['skeleton_local']);local=np.array(list(animal['skeleton_local'].values()))
            world=local@data.xmat[body].reshape(3,3).T+data.xpos[body]
            uv,z=project(world,data.cam_xpos[cam],rotation,self.width,self.height,model.cam_fovy[cam])
            points={}
            for name,p,d,xyz in zip(names,uv,z,world):
                inside=bool(d>0 and 0<=p[0]<self.width and 0<=p[1]<self.height)
                visible=False
                if inside:
                    x,y=np.round(p).astype(int);x=min(x,self.width-1);y=min(y,self.height-1)
                    ys=slice(max(0,y-3),min(self.height,y+4));xs=slice(max(0,x-3),min(self.width,x+4))
                    belongs=(owners[ys,xs]==index)&(np.abs(depth[ys,xs]-d)<.18)
                    visible=bool(np.any(belongs))
                points[name]=dict(pixel_xy=p.tolist() if d>0 else None,world_xyz=xyz.tolist(),
                                  in_frame=inside,visible=visible,source='simulator_ground_truth')
            bbox=[int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())]
            draw.rectangle(bbox,outline=(80,245,100),width=2)
            draw.text((bbox[0]+2,max(14,bbox[1]-12)),animal['compartment_id'],fill=(120,255,130),stroke_width=1,stroke_fill=(0,0,0))
            for a,b in animal['skeleton_edges']:
                pa,pb=points[a],points[b]
                if pa['in_frame'] and pb['in_frame']:
                    visible=pa['visible'] and pb['visible']
                    if visible:draw.line([tuple(pa['pixel_xy']),tuple(pb['pixel_xy'])],fill=(50,210,255),width=2)
            for point in points.values():
                if point['in_frame']:
                    x,y=point['pixel_xy'];box=(x-2,y-2,x+2,y+2)
                    draw.ellipse(box,fill=(255,220,65) if point['visible'] else None,outline=(255,220,65) if point['visible'] else (145,145,145))
            labels.append(dict(animal_id=animal['id'],compartment_id=animal['compartment_id'],bbox_xyxy=bbox,
                bbox_kind='visible instance segmentation bounds, not amodal',visible_pixels=len(xx),keypoints=points,
                skeleton_edges=animal['skeleton_edges'],pose_world=dict(position_m=data.xpos[body].tolist(),quaternion_wxyz=data.xquat[body].tolist()),
                source='simulation ground truth; NOT inference by a detector or pose estimator'))
        draw.rectangle((0,0,self.width,13),fill=(8,20,24))
        draw.text((4,1),'SIM GT | bbox + rigid skeleton | grey rings: occluded',fill=(200,245,240))
        return np.asarray(image),labels
