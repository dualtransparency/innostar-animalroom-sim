"""Parametric visual specification; metres, Z up. No animal occupancy inferred."""
import math

def cage_parts(cage_id, center, front_sign):
    # Local x = 800mm along row, y = 900mm depth. front_sign faces central aisle.
    cx,cy=center
    parts=[]
    def box(name,p,s,mat='steel304'):
        parts.append(dict(id=f'{cage_id}__{name}',type='box',center=[cx+p[0],cy+p[1],p[2]],size=s,material=mat,semantic_id=cage_id))
    def rod(name,a,b,r=.002,mat='steel304'):
        parts.append(dict(id=f'{cage_id}__{name}',type='cylinder',a=[cx+a[0],cy+a[1],a[2]],b=[cx+b[0],cy+b[1],b[2]],radius=r,material=mat,semantic_id=cage_id))
    # 130mm caster envelope; frame top exactly 2160mm, physical XY envelope 800x900.
    for ix,x in enumerate([-.385,.385]):
        for iy,y in enumerate([-.435,.435]):
            box(f'post_{ix}_{iy}',[x,y,1.145],[.03,.03,2.03])
            box(f'caster_fork_{ix}_{iy}',[x,y,.105],[.025,.025,.05])
            # Wheel centres inset to keep the complete wheel within 800x900mm.
            wx=x*.90;wy=y*.91
            rod(f'caster_{ix}_{iy}',[wx-.014,wy,.045],[wx+.014,wy,.045],.045,'rubber')
    for lev,z in enumerate([.145,1.145,2.145]):
        for y in [-.435,.435]:box(f'railx_{lev}_{y}',[0,y,z],[.8,.03,.03])
        for x in [-.385,.385]:box(f'raily_{lev}_{x}',[x,0,z],[.03,.84,.03])
    for tier,z0 in [('D',.27),('U',1.27)]:
        sid=f'{cage_id.rsplit("-",1)[0]}-{tier}-{cage_id.rsplit("-",1)[1]}'
        start=len(parts)
        # Underside of animal deck to tray top = 120mm. Tray slope is visual only.
        box(f'{tier}_flush_tray',[0,0,z0-.13075],[.735,.835,.012],'tray')
        for y in [-.414,.414]:box(f'{tier}_tray_lip_{y}',[0,y,z0-.104],[.74,.012,.048],'tray')
        for k in range(18):rod(f'{tier}_floor_{k}',[-.365,-.41+k*.048,z0],[.365,-.41+k*.048,z0],.00475)
        for k in range(19):rod(f'{tier}_roof_{k}',[-.36+k*.04,-.42,z0+.85],[-.36+k*.04,.42,z0+.85])
        for k in range(9):rod(f'{tier}_roof_cross_{k}',[-.37,-.4+k*.10,z0+.85],[.37,-.4+k*.10,z0+.85])
        # Front and rear bar mesh, 4mm bars; two front door outlines and pull latch.
        for face in [-1,1]:
            y=face*.433
            for k in range(19):rod(f'{tier}_v_{face}_{k}',[-.36+k*.04,y,z0+.012],[-.36+k*.04,y,z0+.84])
            for k in range(1,9):rod(f'{tier}_h_{face}_{k}',[-.37,y,z0+k*.095],[.37,y,z0+k*.095])
        for side in [-1,1]:
            x=side*.382
            for k in range(21):rod(f'{tier}_side_{side}_{k}',[x,-.40+k*.04,z0],[x,-.40+k*.04,z0+.84])
            for k in range(1,9):rod(f'{tier}_side_h_{side}_{k}',[x,-.42,z0+k*.095],[x,.42,z0+k*.095])
            # 420 x 850mm side access door, 9.5mm perimeter rods.
            for y in [-.21,.21]:rod(f'{tier}_side_door_v_{side}_{y}',[x,y,z0],[x,y,z0+.85],.00475)
            for z in [z0,z0+.85]:rod(f'{tier}_side_door_h_{side}_{z}',[x,-.21,z],[x,.21,z],.00475)
            box(f'{tier}_side_latch_{side}',[x,0,z0+.43],[.022,.08,.025],'latch')
        yf=front_sign*.441
        for x in [-.21,.21]:rod(f'{tier}_front_door_v_{x}',[x,yf,z0],[x,yf,z0+.85],.00475)
        for z in [z0,z0+.85]:rod(f'{tier}_front_door_h_{z}',[-.21,yf,z],[.21,yf,z],.00475)
        box(f'{tier}_latch',[.23,yf,z0+.40],[.08,.018,.025],'latch')
        box(f'{tier}_id_plate',[0,yf,z0+.73],[.32,.012,.085],'label')
        box(f'{tier}_feeder',[.28,front_sign*.37,z0+.22],[.17,.12,.12],'tray')
        for part in parts[start:]:part['semantic_id']=sid
    box('unit_id_plate',[0,front_sign*.441,2.075],[.32,.012,.085],'label')
    return parts
