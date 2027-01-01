from retain import *
import MeshPart,Mesh
def save(name,parts):
 doc=A.newDocument()
 for g,seq in parts.items():
  o=doc.addObject('Part::Feature',g)
  o.Shape=C([s for s,c in seq]) if len(seq)>1 else seq[0][0]
  o.addProperty('App::PropertyStringList','Palette').Palette=[c for s,c in seq]
 doc.recompute();doc.saveAs(str(Path(name+'.FCStd').resolve()));A.closeDocument(doc.Name)
 f=load(name+'.FCStd')
 for o in f.Objects:assert o.Shape.isValid(),o.Name
 print(name,'valid',len(f.Objects),flush=True)
 A.closeDocument(f.Name)
save('A1-E-K64F',data)
keys=['Spine','Door','RadioBridge','BuckBridge','Crown']
save('MountingParts',{g:data[g] for g in keys})
# Local PCB coordinates, lower left of board bounding box at origin.
zero=V(-14,*k64.yz(*k64.info['bounds'][:2]))
P=A.Placement(zero,A.Rotation(Y,V(0,0,1),X,'ZXY')).inverse()
local={}
for i,(t,c) in enumerate(data['Controller']):
 name=('PCB J1 J2 J3 J4 HeaderTails J22 J22Tongue J26 J26Tongue J13 Contacts EthernetTails SW1 Button1 SW2 Button2 SW3 Button3 U14 U5 U13 U8 J15 J9 DebugPins J21A J21B').split()[i]
 a=t.copy();a.Placement=P.multiply(a.Placement)
 local[name]=[(a,c)]
save('FRDM-K64F-E',local)
s=C([seq[0][0] for seq in local.values()])
file=str(Path('FRDM-K64F-E.step').resolve())
s.exportStep(file)
r=Part.read(file)
print('STEP',len(r.Solids),r.isValid(),local['PCB'][0][0].BoundBox)
assert r.isValid() and len(r.Solids)==len(s.Solids)
Path('trial').mkdir(exist_ok=True)
for g in keys:
 t=data[g][0][0].copy()
 assert len(t.Solids)==1
 if g!='Crown':t.rotate(V(),Y,90 if g in ('Door','BuckBridge') else -90)
 bb=t.BoundBox;t.translate(V(-bb.XMin,-bb.YMin,-bb.ZMin))
 a=MeshPart.meshFromShape(Shape=t,LinearDeflection=.035,AngularDeflection=.17,Relative=False)
 file='trial/'+g+'.stl';a.write(file);m=Mesh.Mesh(file)
 print(g,m.isSolid(),m.BoundBox,flush=True)
 assert m.isSolid()
