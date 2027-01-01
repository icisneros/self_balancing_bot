"""Rotate the HC-05 as a unit with its retainer. Run with FreeCAD Python and ../../scripts on PYTHONPATH."""
import FreeCAD as A,Part,views,math,json
from pathlib import Path
V=A.Vector
src=A.openDocument(str(Path('../a1_motor/A1-E-Motor.FCStd').resolve()))
parts={o.Name:list(zip(o.Shape.childShapes(),o.Palette)) for o in src.Objects}
def shift(a,dy,dz):
 a=a.copy();a.translate(V(0,dy,dz));return a
def comp(seq):return Part.makeCompound([a for a,c in seq])
old=parts['Radio']
radio=[]
for a,c in old:
 t=a.copy()
 t.rotate(V(0,32,87),V(1,0,0),180)
 radio.append((shift(t,11,-17),c))
parts['Radio']=radio
# Six positions reserve the full connector strip regardless of pin use.
plugs=[];bends=[]
for a,c in radio[3:9]:
 y=a.BoundBox.Center.y
 body=Part.makeBox(2.4,2.4,12,V(-15.7,y-1.2,89))
 slot=Part.makeBox(1.1,1.1,6.1,V(-15.05,y-.55,88.9))
 plugs.append((body.cut(slot),'465766'))
 p=[V(-14.5+6*(1-math.cos(i*math.pi/20)),y,101.15+6*math.sin(i*math.pi/20)) for i in range(11)]
 bends.append((Part.makeCompound([Part.makeCylinder(.75,(b-a).Length,a,b-a) for a,b in zip(p,p[1:])]),'8babb7'))
parts['PlugAllowance']=plugs
parts['BendAllowance']=bends
for g in ['Radio','PlugAllowance','BendAllowance']:
 for a,c in parts[g]:
  for h,seq in parts.items():
   if h==g:continue
   for b,k in seq:
    if a.BoundBox.intersect(b.BoundBox):assert a.common(b).Volume<.001,(g,h)
for a,c in plugs:
 q=a.BoundBox
 sweep=Part.makeBox(q.XLength,q.YLength,19,V(q.XMin,q.YMin,89))
 for h,seq in parts.items():
  if h in ('Radio','PlugAllowance','BendAllowance'):continue
  for b,k in seq:
   if sweep.BoundBox.intersect(b.BoundBox):assert sweep.common(b).Volume<.001,h
def gap(seq):return round(comp(parts['MotorExits']).distToShape(comp(seq))[0],3)
metrics=dict(old_exit_gap=gap(old),new_exit_gap=gap(radio),new_side_gap=round(55-comp(radio).BoundBox.YMax,2),pcb_channel=round(radio[0][0].BoundBox.YMin-parts['Shield'][0][0].BoundBox.YMax,2),regulator_gap=round(comp(bends).distToShape(comp(parts['Regulator']))[0],2))
print(metrics,flush=True)
out=A.newDocument()
meshes={}
for g,seq in parts.items():
 o=out.addObject('Part::Feature',g);o.Shape=comp(seq)
 o.addProperty('App::PropertyStringList','Palette').Palette=[c for a,c in seq]
 if g not in ('Base','Crown','Clamps','Door'):
  meshes[g]=[views.mesh(a,c) for a,c in seq]
out.recompute()
path=str(Path('A1-E-Radio.FCStd').resolve())
out.saveAs(path);A.closeDocument(out.Name)
views.items=sum([v for k,v in meshes.items() if 'Allowance' not in k],[])
views.render((1,-.65,.25),0,6).save('Radio.png')
views.items=sum(meshes.values(),[])
views.render((1,0,0),0,7).save('Clearance.png')
r=A.openDocument(path)
assert all(o.Shape.isValid() for o in r.Objects)
assert all(abs(r.getObject(g).Shape.BoundBox.ZMin-src.getObject(g).Shape.BoundBox.ZMin)<1e-5 for g in ['Shield','Spine','Controller','Regulator'])
Path('clearance.json').write_text(json.dumps(metrics,indent=2)+'\n')
print('Readback passed')
