import os,sys,json
from pathlib import Path
if os.environ.get('PATH_TO_FREECAD_LIBDIR'):sys.path.insert(0,os.environ['PATH_TO_FREECAD_LIBDIR'])
import FreeCAD as A,Part
R=Path(__file__).resolve().parents[1];src=R.parent/'robot_redesign_v3/reference/leaf_brep';out={}
for n in ['Part__Feature764','Part__Feature765','Part__Feature743','Part__Feature744','Part__Feature1185','Part__Feature1245','Part__Feature964','Part__Feature086','Part__Feature087','Part__Feature088','Part__Feature089','Part__Feature097']:
 s=Part.Shape();s.read(str(src/f'{n}.brep'));rows=[]
 for f in s.Faces:
  c=f.Surface
  if type(c).__name__=='Cylinder' and c.Radius>10:rows.append({'radius':c.Radius,'area':f.Area,'axis':list(c.Axis),'point':list(c.Center)})
 out[n]={'solids':len(s.Solids),'cylinders':sorted(rows,key=lambda x:-x['area'])[:8],'bounds':[[s.BoundBox.XMin,s.BoundBox.YMin,s.BoundBox.ZMin],[s.BoundBox.XMax,s.BoundBox.YMax,s.BoundBox.ZMax]],'top_faces':[{'area':f.Area,'com':list(f.CenterOfMass)} for f in s.Faces if type(f.Surface).__name__=='Plane' and abs(f.normalAt(0,0).z)>.99 and f.CenterOfMass.z>s.BoundBox.ZMax-5]}
(R/'reference/geometry_inspection.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=1))
