"""Original parametric canine cages and small tricolour beagle visual proxies."""
import math


def dog_cage_parts(cid, center, front, spec):
    cx,cy=center;w,d,h=spec['width_m'],spec['depth_m'],spec['height_m'];parts=[]
    def point(p):return [cx+p[0],cy+p[1],p[2]]
    def box(name,p,size,mat='steel304',sid=None):
        parts.append(dict(id=cid+'__'+name,type='box',center=point(p),size=size,material=mat,semantic_id=sid or cid))
    def rod(name,a,b,r=.002,mat='steel304',sid=None):
        parts.append(dict(id=cid+'__'+name,type='cylinder',a=point(a),b=point(b),radius=r,material=mat,semantic_id=sid or cid))
    for ix,x in enumerate([-w/2+.015,w/2-.015]):
        for iy,y in enumerate([-d/2+.015,d/2-.015]):
            box(f'post_{ix}_{iy}',[x,y,(.13+h)/2],[.03,.03,h-.13])
            box(f'caster_fork_{ix}_{iy}',[x*.95,y*.92,.105],[.025,.025,.05])
            rod(f'caster_{ix}_{iy}',[x*.95-.015,y*.92,.045],[x*.95+.015,y*.92,.045],.045,'rubber')
    for tier,z0 in zip(['D','U'],spec['deck_heights_m']):
        sid=f'{cid.rsplit("-",1)[0]}-{tier}-{cid.rsplit("-",1)[1]}'
        start=len(parts);top=z0+.885
        for z in [z0-.015,top]:
            for y in [-d/2+.015,d/2-.015]:box(f'{tier}_railx_{z}_{y}',[0,y,z],[w,.03,.03])
            for x in [-w/2+.015,w/2-.015]:box(f'{tier}_raily_{z}_{x}',[x,0,z],[.03,d-.06,.03])
        # 1 mm tray: deck rod underside to tray sheet upper surface = 120 mm.
        tray_z=z0-.004-.120-.0005
        box(f'{tier}_flush_tray',[0,0,tray_z],[w-.06,d-.06,.001],'tray')
        for y in [-d/2+.035,d/2-.035]:box(f'{tier}_tray_lip_{y}',[0,y,tray_z+.010],[w-.06,.001,.021],'tray')
        for k in range(23):
            y=-d/2+.045+k*(d-.09)/22
            rod(f'{tier}_floor_{k}',[-w/2+.03,y,z0],[w/2-.03,y,z0],.004)
        # 4 mm rods / 25.4 mm clear square roof grid. Perimeter closes residuals.
        for k in range(math.floor((w-.06)/.0294)+1):
            x=-w/2+.03+k*.0294
            rod(f'{tier}_roofx_{k}',[x,-d/2+.03,top],[x,d/2-.03,top])
        for k in range(math.floor((d-.06)/.0294)+1):
            y=-d/2+.03+k*.0294
            rod(f'{tier}_roofy_{k}',[-w/2+.03,y,top],[w/2-.03,y,top])
        yf=front*(d/2-.015)
        for k in range(26):
            x=-.50+k*.04
            rod(f'{tier}_front_bar_{k}',[x,yf,z0+.015],[x,yf,top-.015],.004)
        for x in [-w/2+.024,w/2-.024]:rod(f'{tier}_front_frame_v_{x}',[x,yf,z0],[x,yf,top],.00475)
        for z in [z0,top]:rod(f'{tier}_front_frame_h_{z}',[-w/2+.024,yf,z],[w/2-.024,yf,z],.00475)
        box(f'{tier}_rear_sheet',[0,-front*(d/2-.017),z0+.435],[w-.06,.001,.87])
        for side in [-1,1]:
            x=side*(w/2-.017)
            box(f'{tier}_side_lower_{side}',[x,0,z0+.24],[.001,d-.06,.48])
            for k in range(30):
                y=-d/2+.04+k*(d-.08)/29
                rod(f'{tier}_side_upper_{side}_{k}',[x,y,z0+.49],[x,y,z0+.88])
            for k in range(14):
                z=z0+.49+k*.0294
                rod(f'{tier}_side_cross_{side}_{k}',[x,-d/2+.03,z],[x,d/2-.03,z])
            for y in [-.215,.215]:rod(f'{tier}_side_door_v_{side}_{y}',[x,y,z0-.01],[x,y,z0+.89],.00475)
            for z in [z0-.01,z0+.89]:rod(f'{tier}_side_door_h_{side}_{z}',[x,-.215,z],[x,.215,z],.00475)
            box(f'{tier}_side_latch_{side}',[x,0,z0+.46],[.025,.08,.025],'latch')
        box(f'{tier}_front_latch',[.41,yf,z0+.45],[.07,.02,.025],'latch')
        box(f'{tier}_id_plate',[0,yf,z0+.76],[.36,.012,.075],'label')
        # Shallow feeder in the corner, not a collision/animal interaction model.
        box(f'{tier}_feeder',[.42,front*.36,z0+.07],[.13,.13,.08],'tray')
        for p in parts[start:]:p['semantic_id']=sid
    box('unit_id_plate',[0,front*(d/2-.015),2.185],[.36,.012,.075],'label')
    return parts


COLORS={'dog_white':[.91,.88,.80,1],'dog_tan':[.56,.27,.10,1],
        'dog_black':[.055,.041,.032,1],'animal_face':[.035,.027,.023,1],
        'animal_eye':[.012,.01,.008,1],'animal_eye_glint':[.99,.97,.9,1]}


def beagle_geometry(aid, center, deck_z, front):
    """~0.69 m nose-to-tail envelope, ~0.47 m head height; no limb joints."""
    cx,cy=center;parts=[]
    def pos(p):return [cx+p[0],cy+front*p[1],deck_z+.009+p[2]]
    def oval(name,p,r,mat):
        parts.append(dict(id=aid+'__'+name,type='ellipsoid',center=pos(p),radii=r,
            material=mat,rgba=COLORS[mat],semantic_id=aid,collision=False,category='animal'))
    def limb(name,a,b,r,mat):
        parts.append(dict(id=aid+'__'+name,type='capsule',a=pos(a),b=pos(b),radius=r,
            material=mat,rgba=COLORS[mat],semantic_id=aid,collision=False,category='animal'))
    oval('body',[0,-.015,.27],[.105,.205,.108],'dog_white')
    oval('saddle',[0,-.04,.315],[.106,.173,.075],'dog_black')
    oval('chest',[0,.135,.285],[.093,.067,.11],'dog_white')
    limb('neck',[0,.12,.30],[0,.175,.38],.071,'dog_tan')
    oval('head',[0,.18,.399],[.084,.087,.071],'dog_tan')
    oval('blaze',[0,.241,.426],[.023,.027,.043],'dog_white')
    oval('muzzle',[0,.255,.378],[.058,.067,.039],'dog_white')
    oval('nose',[0,.312,.391],[.030,.015,.021],'animal_face')
    for side in [-1,1]:
        name='left' if side<0 else 'right'
        oval(name+'_floppy_ear',[side*.089,.154,.354],[.027,.055,.093],'dog_tan')
        oval(name+'_eye',[side*.047,.245,.419],[.012,.008,.011],'animal_eye')
        oval(name+'_eye_glint',[side*.047,.251,.423],[.003,.002,.003],'animal_eye_glint')
        for end,y in [('front',.12),('hind',-.15)]:
            limb(name+'_'+end+'_upper',[side*.073,y,.265],[side*.083,y-.015,.135],.032,'dog_tan')
            limb(name+'_'+end+'_lower',[side*.083,y-.015,.135],[side*.084,y+.008,.037],.022,'dog_white')
            oval(name+'_'+end+'_paw',[side*.084,y+.025,.021],[.031,.046,.020],'dog_white')
    limb('tail_base',[0,-.20,.31],[0,-.29,.36],.023,'dog_tan')
    limb('tail_upper',[0,-.29,.36],[.018,-.345,.415],.016,'dog_white')
    skeleton={'pelvis':[0,-.15,.27],'spine':[0,0,.29],'neck':[0,.14,.34],
              'head':[0,.18,.399],'nose':[0,.312,.391],'tail_base':[0,-.20,.31],'tail_tip':[.018,-.345,.415]}
    edges=[('pelvis','spine'),('spine','neck'),('neck','head'),('head','nose'),('pelvis','tail_base'),('tail_base','tail_tip')]
    for side,sign in [('left',-1),('right',1)]:
        for end,y,parent in [('front',.12,'neck'),('hind',-.15,'pelvis')]:
            prefix=side+'_'+end
            skeleton[prefix+'_root']=[sign*.073,y,.265]
            skeleton[prefix+'_knee']=[sign*.083,y-.015,.135]
            skeleton[prefix+'_paw']=[sign*.084,y+.025,.021]
            edges.extend([(parent,prefix+'_root'),(prefix+'_root',prefix+'_knee'),(prefix+'_knee',prefix+'_paw')])
    return parts,{k:pos(v) for k,v in skeleton.items()},edges
