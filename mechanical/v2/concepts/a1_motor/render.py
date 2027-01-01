import motor as m
from motor import A,C,views,Path
for state in [True,False]:
 m.make(state)
 if state:
  d=A.newDocument()
  for g,items in m.data.items():
   o=d.addObject('Part::Feature',g)
   o.Shape=C([a for a,c in items])
   o.addProperty('App::PropertyStringList','Palette').Palette=[c for a,c in items]
  d.recompute()
  d.saveAs(str(Path('A1-E-Motor.FCStd').resolve()));A.closeDocument(d.Name)
  print('saved',flush=True)
 meshes=[]
 for g,items in m.data.items():
  if g in ['Base','Crown','Clamps','Door']:continue
  for a,c in items:
   _,_,pts,col=views.mesh(a,c)
   meshes.append((g,0,pts,col))
 views.items=meshes
 views.render((1,0,0),0,7).save('/tmp/orient'+str(int(state))+'.png')
 if state:
  views.render((1,-.89,.38),0,6).save('Routed.png')
