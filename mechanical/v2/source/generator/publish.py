from assembly import *
import MeshPart,Mesh
import assembly_tree
def save(name,parts,organized=False):
 doc=A.newDocument()
 for g,seq in parts.items():
  o=doc.addObject('Part::Feature',g)
  o.Shape=C([s for s,c in seq]) if len(seq)>1 else seq[0][0]
  o.addProperty('App::PropertyStringList','Palette').Palette=[c for s,c in seq]
 if organized:assembly_tree.organize(doc)
 doc.recompute();doc.saveAs(str(Path(name+'.FCStd').resolve()));A.closeDocument(doc.Name)
 f=load(name+'.FCStd')
 for g in parts:assert f.getObject(g).Shape.isValid(),g
 print(name,'valid',len(f.Objects),flush=True)
out=Path('../baseline').resolve()
dest=out.parent/'stl_files'
dest.mkdir(exist_ok=True,parents=True)
(out/'samples').mkdir(parents=True,exist_ok=True)
placed={g:[(installed(s),c) for s,c in seq] for g,seq in data.items()}
save(str(out/'assembly'),assembly_tree.components(placed),organized=True)
# Explicit source shapes for the complete print set. No tray or cover stops.
jobs=[
 ('01_MotorTub','Base',16,X,0),
 ('02_LeftMotorPlate','Base',7,X,90),
 ('03_RightMotorPlate','Base',6,X,-90),
 ('04_MiddleFrame','Spine',0,Y,-90),
 ('05_MiddleCover','Door',0,Y,90),
 ('06_RegulatorBridge','BuckBridge',0,Y,90),
 ('07_RockerKeeper','Switch',1,X,90),
 ('08_BluetoothBridge','RadioBridge',0,Y,90),
 ('09_BatteryCrown','Crown',0,Y,-90),
 ('10_BatteryHatch','Hatch',0,Y,90),
 ('11_MotorRetainer','Base',17,X,0)]
parts={name[3:]:[placed[g][i]] for name,g,i,_,_ in jobs}
save(str(out/'printed_parts'),parts)
middle=C([parts[n[3:]][0][0] for n,*_ in jobs[3:8]])
middle.exportStep(str(out/'middle_module.step'))
r=Part.read(str(out/'middle_module.step'))
assert r.isValid() and len(r.Solids)==5
manifest={}
import re
def mesh_name(name):
 return re.sub('([a-z])([A-Z])',r'\1_\2',name).lower()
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
for n,g,i,axis,angle in jobs:mesh('../stl_files/'+mesh_name(n),placed[g][i][0],axis,angle)
for name,y,z,w,h,l in [('ControlBay',-69,113,101,59,36),('RadioSeat',21,45,35,50,12),('RegulatorSeat',32,103,22,26,12),('FuseSeat',34,146,15,28,12),('PowerSeat',-12,95,31,17,13)]:
 mesh('samples/'+mesh_name(name),back.common(b(-23,y,z,l,w,h)).removeSplitter(),Y,-90)
(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
assert all(s['passed'] for s in manifest.values())
