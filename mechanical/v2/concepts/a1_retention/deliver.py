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
save('A1-E-Retention',data)
keys=['Spine','Door','RadioBridge','BuckBridge','Crown']
save('MountingParts',{g:data[g] for g in keys})
# Shield STEP in its original EAGLE coordinates, with the six plated holes left vacant.
p=A.Placement(V(-14,18.08,93.84),A.Rotation(V(0,-1,0),V(0,0,-1),V(1,0,0),'ZXY')).inverse()
sh=[]
for g in ('PCB','Land','Tails','SMD','Drivers','Protection','Reset','Passives','Cans','Terminals','Pins','VIN','BentPins','Sockets','HeaderSolder'):
 for a,c in data[g]:
  t=a.copy();t.Placement=p.multiply(t.Placement);sh.append(t)
C(sh).exportStep(str(Path('Shield23-NoServo.step').resolve()))
re=Part.read(str(Path('Shield23-NoServo.step').resolve()))
assert re.isValid() and len(re.Solids)==len(C(sh).Solids)
print('Step verified',len(re.Solids),flush=True)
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
u=compound('Regulator')
u.exportStep(str(Path('S7V8F5-Header.step').resolve()))
check=Part.read(str(Path('S7V8F5-Header.step').resolve()))
assert check.isValid() and len(check.Solids)==len(u.Solids)
print('U1 STEP solids',len(check.Solids))
