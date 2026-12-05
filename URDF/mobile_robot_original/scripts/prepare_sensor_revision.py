#!/usr/bin/env python3
"""FreeCAD: restore agreed sensor/clip geometry and open original base covers.

Uses the original workstation CAD archive; deployed URDF/MJCF is self-contained.
Does not import any redesigned exterior shell.
"""
import os,sys,json
from pathlib import Path
if os.environ.get('PATH_TO_FREECAD_LIBDIR'):sys.path.insert(0,os.environ['PATH_TO_FREECAD_LIBDIR'])
import FreeCAD as A,Part,MeshPart
R=Path(__file__).resolve().parents[1];W=R.parent;V=A.Vector
src=W/'robot_redesign_v3/reference/leaf_brep';probes=W/'robot_redesign_v3/D_FLUENT/brep'
dest=R/'reference/sensor_revision';dest.mkdir(exist_ok=True)
cfg=json.loads((R/'config/range_sensors.json').read_text());rows=[];sensors=[]
(dest/'source_layout.json').write_text((probes.parent/'sensor_layout.json').read_text())
def read(path):s=Part.Shape();s.read(str(path));return s
def export(shape,name):
    shape.exportBrep(str(dest/(name+'.brep')))
    MeshPart.meshFromShape(Shape=shape,LinearDeflection=.13,AngularDeflection=.17,Relative=False).write(str(dest/(name+'.stl')))
for p in cfg['sensors']:
    x,y,z=p['link_xyz'];c=V(-y*1000,x*1000,z*1000)
    axis={'FRONT':V(0,1,0),'REAR':V(0,-1,0),'LEFT':V(-1,0,0),'RIGHT':V(1,0,0)}[p['source_suffix']]
    pieces={}
    for role,prefix in [('body','PROBE_'),('face','PROBE_FACE_'),('clip','PROBE_SADDLE_')]:
        name=prefix+p['source_suffix'];shape=read(probes/(name+'.brep'));export(shape,name);pieces[role]=shape
    sensors.append((p,c,axis,pieces))
# Close the obsolete large, angled MID-360 opening on the original front shell.
# Its axis, centre and bore radius come from the original BREP cylindrical faces.
n=V(0,.5701040096663992,.8215725276336193);center=V(0,219.4528127645798,357.485324343509)
plug=Part.makeCylinder(28.2,1.5,center+n*.01,-n)
original={}
for name,sign in [('Part__Feature1182',-1),('Part__Feature1183',1)]:
    before=read(src/(name+'.brep'));original[name]=before
    half=Part.makeBox(400,800,600,V(-400 if sign<0 else 0,-400,0))
    shape=before.fuse(plug.common(half)).removeSplitter()
    for p,c,a,pieces in sensors:
        if p['name'] in ['left','right']:
            # Original side shell sits inboard of the plate edge. A local collar
            # covers the projecting probe barrel, leaving the front rim visible.
            collar=Part.makeCone(24,19,28.5,c-a*27,a).common(half)
            if not collar.isNull():shape=shape.fuse(collar)
        # Cut a clear outward sight channel without relocating the actual probe.
        radius=15.6 if p['name'] in ['left','right'] else 17.0
        shape=shape.cut(Part.makeCylinder(radius,112,c-a*28,a))
        # Keep the original source clip clear of the thin lower shell edge.
        shape=shape.cut(pieces['clip']).removeSplitter()
    assert shape.isValid() and shape.Volume>0,name
    export(shape,name)
    rows.append(dict(part=name,valid=shape.isValid(),solids=len(shape.Solids),
        original_volume_mm3=before.Volume,updated_volume_mm3=shape.Volume,
        modification='Original shell with four probe sight channels, side barrel collars and closed obsolete MID-360 hole'))
# Mechanical geometry check against the exact original cover, not the render mesh.
shells=[read(dest/(n+'.brep')) for n in original]
checks=[]
for p,c,a,pieces in sensors:
    front=c+a*cfg['sensing_face_offset_m']*1000
    beam=Part.makeCylinder(11.5,100,front+a*.05,a)
    checks.append(dict(name=p['name'],outward_aperture_obstruction_mm3=sum(s.common(beam).Volume for s in shells),
        sensor_shell_overlap_mm3=sum(s.common(pieces['body']).Volume for s in shells),
        clip_shell_overlap_mm3=sum(s.common(pieces['clip']).Volume for s in shells)))
assert all(abs(c['outward_aperture_obstruction_mm3'])<1e-4 and abs(c['sensor_shell_overlap_mm3'])<1e-4 and abs(c['clip_shell_overlap_mm3'])<1e-4 for c in checks),checks
report=dict(revision='v2',cover_changes=rows,clearance_checks=checks,
    note='Aperture clearance tested along horizontal sensing direction. Actual device FOV and sensor-specific physics not specified.')
(R/'checks/sensor_clearance_report.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2),flush=True)
