"""One GLFW/MuJoCo window: interactive 3D + three vertically stacked sensors.

Uses MuJoCo's public mjv/mjr rendering API, not OS window embedding or Tk.
"""
import time
from contextlib import nullcontext
import glfw
import mujoco
import numpy as np
from PIL import Image
from OpenGL import GL
from pathlib import Path
from .scene_graph_view import SceneGraphView
from .window_recording import WindowRecording

class UnifiedViewer:
    def __init__(self,model,data,visible=True,graph=None,facility=None,output=None,mission_options=None):
        self.model,self.data=model,data
        if not glfw.init():raise RuntimeError('GLFW desktop initialization failed')
        glfw.window_hint(glfw.VISIBLE,glfw.TRUE if visible else glfw.FALSE)
        title=(facility or {}).get('window_title','InnoStar v5 | Mission / Views / Scene Graph / Recording')
        self.window=glfw.create_window(1520,1000,title,None,None)
        glfw.window_hint(glfw.VISIBLE,glfw.TRUE)
        if not self.window:raise RuntimeError('Cannot create integrated MuJoCo window')
        glfw.set_window_size_limits(self.window,960,720,glfw.DONT_CARE,glfw.DONT_CARE)
        glfw.make_context_current(self.window);glfw.swap_interval(0)
        self.scene=mujoco.MjvScene(model,maxgeom=model.ngeom+1000)
        self.context=mujoco.MjrContext(model,mujoco.mjtFontScale.mjFONTSCALE_100)
        self.cam=mujoco.MjvCamera();mujoco.mjv_defaultCamera(self.cam)
        self.opt=mujoco.MjvOption();self.pert=mujoco.MjvPerturb()
        self.mode='auto';self.paused=False;self.camera_follow=True;self.night=False;self.annotations=True
        self.alive=True;self.bundle=None;self.metadata={};self.texts=None;self.next_draw=0.
        self.targets={};self.actual={};self.sliders=[];self.buttons=[];self.drag=None;self.last_mouse=None
        self.gaze=['torso_lift','head_pan','head_tilt']
        self.arm_names=[model.actuator(i).name for i in range(model.nu) if model.actuator(i).name not in self.gaze+['wheel_left','wheel_right'] and not model.actuator(i).name.startswith('D-')]
        self.arm_index=0;self.sidebar_width=380;self.image_cache={}
        self.view_mode='follow';self.graph_view=SceneGraphView(graph);self.graph_rect=None;self.graph_drag=False
        self.recording=WindowRecording(Path(output or 'artifacts/interactive')/'recordings')
        self.notice='R: apply & restart | F9: record';self.restart_request=None;self.panel_rects=[]
        facility=facility or {};mission_options=mission_options or {}
        self.room_options=['AUTO']+[r['id'] for r in facility.get('rooms',[])]
        self.spawn_options=['CORRIDOR']+[d['id'] for d in facility.get('doors',[])]
        self.first_room=mission_options.get('first_room') or 'AUTO'
        self.start_door=mission_options.get('start_door') or 'CORRIDOR'
        self.scope=mission_options.get('scope','all')
        robot_bodies={model.body('robot_base').id}
        for i in range(model.nbody):
            if int(model.body_parentid[i]) in robot_bodies:robot_bodies.add(i)
        self.front_geom_ids={i for i in range(model.ngeom) if int(model.geom_bodyid[i]) in robot_bodies or (model.geom(i).name or '').lower().startswith('floor')}
        self.front_indices=None
        glfw.set_key_callback(self.window,self._key)
        glfw.set_mouse_button_callback(self.window,self._button)
        glfw.set_cursor_pos_callback(self.window,self._cursor)
        glfw.set_scroll_callback(self.window,self._scroll)
        self.set_joint_state()

    def lock(self):return nullcontext()
    def is_running(self):
        glfw.poll_events()
        return self.alive and not glfw.window_should_close(self.window)
    def set_texts(self,texts):self.texts=texts
    def set_panels(self,bundle,metadata):
        self.bundle=bundle;self.metadata=metadata;self.image_cache.clear()
    def configure_view(self,mode):
        self.view_mode=mode;self.camera_follow=mode!='overview'
    def cycle_view(self):
        modes=['follow','overview','front'];self.configure_view(modes[(modes.index(self.view_mode)+1)%len(modes)])
    def request_restart(self):
        self.restart_request=dict(first_room=None if self.first_room=='AUTO' else self.first_room,
            start_door=None if self.start_door=='CORRIDOR' else self.start_door,scope=self.scope,
            view_mode=self.view_mode,night=self.night,ui=True)
    def toggle_recording(self):
        try:
            if self.recording.active:
                path=self.recording.stop();self.notice='Saved '+path.name if path else 'No frames captured'
            else:
                self.recording.start();self.notice='Recording main window | F9 to save'
        except Exception as exc:
            self.notice='Recording error: '+str(exc)[:70]
    def _inside_graph(self,x,y):
        r=self.graph_rect
        return r is not None and r.left<=x<=r.left+r.width and r.bottom<=y<=r.bottom+r.height
    def set_joint_state(self):
        for name in self.gaze+self.arm_names:
            aid=self.model.actuator(name).id;jid=int(self.model.actuator_trnid[aid,0])
            self.actual[name]=float(self.data.qpos[self.model.jnt_qposadr[jid]])
        if self.mode=='auto':self.targets.update(self.actual)
    def _toggle_mode(self):
        self.mode='manual' if self.mode=='auto' else 'auto'
        self.targets.update(self.actual)
    def _key(self,window,key,scancode,action,mods):
        if action!=glfw.PRESS:return
        if key==glfw.KEY_ESCAPE:glfw.set_window_should_close(window,True)
        elif key in (glfw.KEY_P,glfw.KEY_SPACE):self.paused=not self.paused
        elif key==glfw.KEY_M:self._toggle_mode()
        elif key==glfw.KEY_G:self.cycle_view()
        elif key==glfw.KEY_R:self.request_restart()
        elif key==glfw.KEY_F9:self.toggle_recording()
        elif key==glfw.KEY_F:self.graph_view.focus()
        elif key==glfw.KEY_N:self.night=not self.night
        elif key==glfw.KEY_B:self.annotations=not self.annotations;self.image_cache.clear()
        elif key==glfw.KEY_J:self.arm_index=(self.arm_index+1)%len(self.arm_names)
        elif key in (glfw.KEY_MINUS,glfw.KEY_EQUAL) and self.mode=='manual':
            name=self.arm_names[self.arm_index];aid=self.model.actuator(name).id
            self.targets[name]=float(np.clip(self.targets[name]+(.04 if key==glfw.KEY_EQUAL else -.04),*self.model.actuator_ctrlrange[aid]))
    def controls(self):
        glfw.poll_events();self.set_joint_state()
        v=w=0.
        if self.mode=='manual' and not self.paused and glfw.get_window_attrib(self.window,glfw.FOCUSED):
            down=lambda key:int(glfw.get_key(self.window,key)==glfw.PRESS)
            v=.20*(down(glfw.KEY_W)-down(glfw.KEY_S));w=.60*(down(glfw.KEY_A)-down(glfw.KEY_D))
        restart=self.restart_request;self.restart_request=None
        return dict(mode=self.mode,paused=self.paused,twist=(v,w),camera_follow=self.camera_follow,view_mode=self.view_mode,night=self.night,restart=restart,
            joint_targets={n:self.targets[n] for n in self.gaze},
            arm_targets={n:self.targets[n] for n in self.arm_names} if self.mode=='manual' else {})
    def _coords(self,x,y):
        w,h=glfw.get_window_size(self.window);fw,fh=glfw.get_framebuffer_size(self.window)
        return x*fw/max(w,1),fh-y*fh/max(h,1)
    def _slider_set(self,x):
        if self.drag and self.mode=='manual':
            name,left,bottom,width,height,low,high=self.drag
            self.targets[name]=float(low+np.clip((x-left)/width,0,1)*(high-low))
    def _button(self,window,button,action,mods):
        x,y=self._coords(*glfw.get_cursor_pos(window));self.last_mouse=(x,y)
        if action==glfw.RELEASE:self.drag=None;self.graph_drag=False;return
        if self._inside_graph(x,y) and button in (glfw.MOUSE_BUTTON_LEFT,glfw.MOUSE_BUTTON_RIGHT):
            r=self.graph_rect;self.graph_drag=True;self.graph_view.pick(x-r.left,r.bottom+r.height-y);return
        if button!=glfw.MOUSE_BUTTON_LEFT:return
        for label,rect,callback in self.buttons:
            if rect.left<=x<=rect.left+rect.width and rect.bottom<=y<=rect.bottom+rect.height:callback();return
        for slider in self.sliders:
            _,left,bottom,width,height,*_=slider
            if left<=x<=left+width and bottom<=y<=bottom+height:
                self.drag=slider;self._slider_set(x);return
    def _cursor(self,window,x,y):
        x,y=self._coords(x,y)
        if self.drag:self._slider_set(x);return
        previous=self.last_mouse;self.last_mouse=(x,y)
        if previous is None:return
        if self.graph_drag:
            self.graph_view.pan(x-previous[0],previous[1]-y);return
        width,height=glfw.get_framebuffer_size(window)
        if x>=width-self.sidebar_width:return
        dx,dy=x-previous[0],y-previous[1]
        shift=glfw.get_key(window,glfw.KEY_LEFT_SHIFT)==glfw.PRESS
        if glfw.get_mouse_button(window,glfw.MOUSE_BUTTON_LEFT)==glfw.PRESS:
            action=mujoco.mjtMouse.mjMOUSE_ROTATE_H if shift else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        elif glfw.get_mouse_button(window,glfw.MOUSE_BUTTON_RIGHT)==glfw.PRESS:
            action=mujoco.mjtMouse.mjMOUSE_MOVE_H if shift else mujoco.mjtMouse.mjMOUSE_MOVE_V
        else:return
        mujoco.mjv_moveCamera(self.model,action,dx/max(height,1),-dy/max(height,1),self.cam)
    def _scroll(self,window,xoffset,yoffset):
        x,y=self._coords(*glfw.get_cursor_pos(window))
        if self._inside_graph(x,y):
            r=self.graph_rect;self.graph_view.zoom_at(1.18**yoffset,x-r.left,r.bottom+r.height-y);return
        if x>=glfw.get_framebuffer_size(window)[0]-self.sidebar_width:return
        mujoco.mjv_moveCamera(self.model,mujoco.mjtMouse.mjMOUSE_ZOOM,0,-.05*yoffset,self.cam)
    def _label(self,rect,text,bg=(.07,.11,.14),fg=(.8,.91,.93)):
        mujoco.mjr_label(rect,mujoco.mjtFont.mjFONT_NORMAL,text,*bg,1.,*fg,self.context)
    def _action(self,name):
        if name=='mode':self._toggle_mode()
        elif name=='pause':self.paused=not self.paused
        elif name=='night':self.night=not self.night
        elif name=='view':self.cycle_view()
        elif name=='record':self.toggle_recording()
        elif name=='first_room':
            self.first_room=self.room_options[(self.room_options.index(self.first_room)+1)%len(self.room_options)]
            if self.scope=='room' and self.first_room=='AUTO' and len(self.room_options)>1:self.first_room=self.room_options[1]
        elif name=='start_door':self.start_door=self.spawn_options[(self.spawn_options.index(self.start_door)+1)%len(self.spawn_options)]
        elif name=='scope':
            self.scope='room' if self.scope=='all' else 'all'
            if self.scope=='room' and self.first_room=='AUTO' and len(self.room_options)>1:self.first_room=self.room_options[1]
        elif name=='restart':self.request_restart()
    def _button_rect(self,name,label,x,y,w,h,callback=None):
        rect=mujoco.MjrRect(int(x),int(y),int(w),int(h))
        self._label(rect,label,bg=(.08,.23,.26))
        self.buttons.append((name,rect,callback or (lambda n=name:self._action(n))))
    def _front_robot_focus(self):
        # Render-only isolation: front inspection remains usable when its camera
        # is beyond a wall/cage. Does not alter model collisions or sensor views.
        if self.front_indices is None:
            self.front_indices=[i for i in range(self.scene.ngeom) if self.scene.geoms[i].objtype==mujoco.mjtObj.mjOBJ_GEOM and self.scene.geoms[i].objid in self.front_geom_ids]
        fields=['type','dataid','objtype','objid','category','texcoord','texid','texrepeat','texuniform','segid','size','pos','mat','rgba','emission','specular','shininess','reflectance','label','camdist','modelrbound','transparent','matid']
        for destination,source in enumerate(self.front_indices):
            if destination==source:continue
            a,b=self.scene.geoms[destination],self.scene.geoms[source]
            for name in fields:
                if not hasattr(a,name):continue
                value=getattr(b,name)
                if isinstance(value,np.ndarray):getattr(a,name)[:]=value
                else:setattr(a,name,value)
        self.scene.ngeom=len(self.front_indices)
    def sync(self,force=False):
        if not self.alive or (not force and time.monotonic()<self.next_draw):return
        self.next_draw=time.monotonic()+1/30
        glfw.make_context_current(self.window)
        w,h=glfw.get_framebuffer_size(self.window)
        if w<1 or h<1:return
        self.sidebar_width=max(300,min(380,int(w*.27)));main_width=w-self.sidebar_width
        GL.glClearColor(.035,.055,.065,1);GL.glClear(GL.GL_COLOR_BUFFER_BIT|GL.GL_DEPTH_BUFFER_BIT)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_WINDOW,self.context)
        viewport=mujoco.MjrRect(0,0,main_width,h)
        mujoco.mjv_updateScene(self.model,self.data,self.opt,self.pert,self.cam,mujoco.mjtCatBit.mjCAT_ALL,self.scene)
        if self.view_mode=='front':self._front_robot_focus()
        mujoco.mjr_render(viewport,self.scene,self.context)
        if self.texts:
            font,where,left,right=self.texts;mujoco.mjr_overlay(font,where,viewport,left,right,self.context)
        x=main_width+8;available=self.sidebar_width-16
        graph_h=max(100,min(220,int(h*.18)));reserved=210+110+graph_h+24+38+20
        image_h=max(36,min(int(available*9/16),(h-reserved)//3-27));image_w=int(image_h*16/9)
        image_x=x+(available-image_w)//2;top=h-8
        self.buttons=[];self.sliders=[];self.panel_rects=[]
        panels=[('RGB | SIM GT bbox + skeleton','rgb_annotated' if self.annotations else 'rgb'),
                ('DEPTH | optical-axis metres 0.2 - 8','depth_color'),
                ('SYNTHETIC LWIR | 18 - 40 C','thermal_color')]
        for title,key in panels:
            self._label(mujoco.MjrRect(x,top-23,available,23),title)
            rect=mujoco.MjrRect(image_x,top-23-image_h,image_w,image_h)
            self.panel_rects.append(rect)
            if self.bundle is not None:
                cache=(key,image_w,image_h)
                if cache not in self.image_cache:
                    resized=Image.fromarray(self.bundle[key]).resize((image_w,image_h),Image.Resampling.BILINEAR)
                    self.image_cache[cache]=np.ascontiguousarray(np.asarray(resized)[::-1])
                mujoco.mjr_drawPixels(self.image_cache[cache].reshape(-1,1),None,rect,self.context)
            else:self._label(rect,'Waiting for sensor frame...')
            top-=image_h+27
        # Scene graph is immediately below the infrared feed.
        self._label(mujoco.MjrRect(x,top-22,available-152,22),'SCENE GRAPH')
        self._button_rect('graph_focus','AUTO' if self.graph_view.auto_focus else 'FOCUS',x+available-150,top-22,72,22,self.graph_view.focus)
        self._button_rect('graph_all','LOCAL' if not self.graph_view.full else 'ALL',x+available-75,top-22,75,22,
            lambda:self.graph_view.show_all() if not self.graph_view.full else self.graph_view.toggle_full())
        self.graph_rect=mujoco.MjrRect(x,top-22-graph_h,available,graph_h)
        graph_rgb=np.ascontiguousarray(self.graph_view.render(available,graph_h)[::-1])
        mujoco.mjr_drawPixels(graph_rgb.reshape(-1,1),None,self.graph_rect,self.context)
        top-=graph_h+23
        for caption in [f'NOW {self.graph_view.current or "-"} | NEXT {self.graph_view.next or "-"}',
                        ('Selected: '+self.graph_view.selected+' ['+self.graph_view.nodes[self.graph_view.selected]['type']+']') if self.graph_view.selected else 'Wheel: zoom | drag: pan | F: auto focus']:
            self._label(mujoco.MjrRect(x,top-18,available,18),caption);top-=18
        top-=4
        self._label(mujoco.MjrRect(x,top-19,available,19),'SPACE / MISSION  (apply to reset)');top-=21
        self._button_rect('first_room','First room: '+self.first_room+'  >',x,top-22,available,22);top-=24
        self._button_rect('start_door','Spawn: '+self.start_door+'  >',x,top-22,available,22);top-=24
        half=(available-3)//2
        self._button_rect('scope','Scope: '+self.scope.upper(),x,top-24,half,24)
        self._button_rect('restart','APPLY + RESTART',x+half+3,top-24,available-half-3,24);top-=29
        bw=(available-12)//5
        for i,(name,label) in enumerate([('mode',self.mode.upper()),('pause','RESUME' if self.paused else 'PAUSE'),('night','DAY' if self.night else 'NIGHT'),('view',self.view_mode.upper()),('record','STOP REC' if self.recording.active else 'REC')]):
            self._button_rect(name,label,x+i*(bw+3),top-24,bw,24)
        top-=28
        for name,short in zip(self.gaze,['Lift travel (m)','Pan (rad)','Tilt (rad)']):
            aid=self.model.actuator(name).id;lo,hi=self.model.actuator_ctrlrange[aid]
            actual=self.actual.get(name,0.);target=self.targets.get(name,actual)
            self._label(mujoco.MjrRect(x,top-19,available,19),f'{short}: {actual:.3f}  cmd {target:.3f}')
            bottom=top-31;rect=mujoco.MjrRect(x+8,bottom,available-16,10)
            mujoco.mjr_rectangle(rect,.17,.23,.27,1)
            fraction=np.clip((target-lo)/(hi-lo),0,1)
            mujoco.mjr_rectangle(mujoco.MjrRect(rect.left,bottom,max(1,int(rect.width*fraction)),10),.20,.72,.67,1)
            self.sliders.append((name,rect.left,bottom-3,rect.width,16,lo,hi));top-=37
        arm=self.arm_names[self.arm_index]
        rows=['M: manual | P: pause | G: view | F9: REC',
              'WASD: drive | drag sliders in MANUAL',
              f'J -/+: {arm}: {self.actual.get(arm,0):.3f}',
              self.notice]
        for row in rows:
            self._label(mujoco.MjrRect(x,top-17,available,17),row);top-=17
        now=time.monotonic()
        if self.recording.due(now):
            try:
                GL.glReadBuffer(GL.GL_BACK);GL.glPixelStorei(GL.GL_PACK_ALIGNMENT,1)
                frame=np.frombuffer(GL.glReadPixels(0,0,w,h,GL.GL_RGB,GL.GL_UNSIGNED_BYTE),dtype=np.uint8).reshape(h,w,3)[::-1]
                self.recording.append(np.ascontiguousarray(frame),self.data.time,now)
            except Exception as exc:
                self.notice='Recording failed: '+str(exc)[:60]
                try:self.recording.stop()
                except Exception:pass
        glfw.swap_buffers(self.window)
    def close(self):
        if not self.alive:return
        try:self.recording.stop()
        except Exception as exc:print('Recording could not be finalized:',exc,flush=True)
        self.alive=False;glfw.make_context_current(self.window);self.context.free();glfw.destroy_window(self.window)
