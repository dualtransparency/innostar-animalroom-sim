import os,sys,json
from pathlib import Path
if os.environ.get("PATH_TO_FREECAD_LIBDIR"):sys.path.insert(0,os.environ["PATH_TO_FREECAD_LIBDIR"])
import FreeCAD as A,Part
R=Path(__file__).resolve().parents[1];S=R.parent/"robot_redesign_v3/reference/leaf_brep";out={}
for name in ["Part__Feature1182","Part__Feature1183","Part__Feature1188"]:
 s=Part.Shape();s.read(str(S/(name+".brep")));data=[]
 for i,f in enumerate(s.Faces):
  surf=f.Surface;p=f.CenterOfMass
  if p.y>180 and p.z>290:
   row=dict(face=i,type=type(surf).__name__,center=list(p),area=f.Area,wires=len(f.Wires))
   if hasattr(surf,"Radius"):row.update(radius=surf.Radius)
   if hasattr(surf,"Axis"):row.update(axis=list(surf.Axis))
   if hasattr(surf,"Center"):row.update(surface_center=list(surf.Center))
   data.append(row)
 out[name]=sorted(data,key=lambda a:-a["area"])
(R/"reference/sensor_shell_inspection.json").write_text(json.dumps(out,indent=2))
for n,data in out.items():print(n,json.dumps(data[:16],indent=1))
