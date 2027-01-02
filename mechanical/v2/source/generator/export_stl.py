"""Mesh the saved Body tips, including frame-derived fit samples."""
import FreeCAD as A, Part, MeshPart, Mesh
from pathlib import Path
import json, re
from part_library import JOBS, load_bodies

out=Path('../baseline').resolve()
X,Y=A.Vector(1,0,0),A.Vector(0,1,0)
V=A.Vector

def mesh_name(name):
 return re.sub('([a-z])([A-Z])',r'\1_\2',name).lower()

def b(x,y,z,w,h,l):
 return Part.makeBox(w,h,l,V(x,y,z))

manifest={}
def mesh(name,source,axis,angle):
 t=source.copy()
 assert t.isValid() and len(t.Solids)==1
 if angle:t.rotate(V(),axis,angle)
 bb=t.optimalBoundingBox(False)
 t.translate(V(-bb.XMin,-bb.YMin,-bb.ZMin))
 size=[bb.XLength,bb.YLength,bb.ZLength]
 file=str(out/(name+'.stl'))
 MeshPart.meshFromShape(Shape=t,LinearDeflection=.025,AngularDeflection=.15,Relative=False).write(file)
 m=Mesh.Mesh(file)
 error=abs(m.Volume/t.Volume-1)
 checks=[m.isSolid(),m.countComponents()==1,not m.hasNonManifolds(),not m.hasSelfIntersections(),error<.002,abs(m.BoundBox.ZMin)<.001,all(abs(a-b)<.03 for a,b in zip(size,(m.BoundBox.XLength,m.BoundBox.YLength,m.BoundBox.ZLength)))]
 print(name,checks,flush=True)
 manifest[name+'.stl']=dict(size_mm=[round(v,3) for v in size],volume_mm3=round(m.Volume,3),volume_error_percent=round(error*100,5),passed=all(checks))

def export(bodies):
 (out.parent/'stl_files').mkdir(exist_ok=True)
 (out/'samples').mkdir(parents=True,exist_ok=True)
 for stem,name,_,_,axis,angle in JOBS:
  mesh('../stl_files/'+stem,bodies[name].Shape,X if axis=='X' else Y,angle)
 back=bodies['Spine'].Shape
 for name,y,z,w,h,l in [('ControlBay',-69,113,101,59,36),('RadioSeat',21,45,35,50,12),('RegulatorSeat',32,103,22,26,12),('FuseSeat',34,146,15,28,12),('PowerSeat',-12,95,31,17,13)]:
  mesh('samples/'+mesh_name(name),back.common(b(-25,y,z,l,w,h)).removeSplitter(),Y,-90)
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
 assert all(s['passed'] for s in manifest.values())

if __name__=='__main__':
 export(load_bodies(Path('../parts')))
