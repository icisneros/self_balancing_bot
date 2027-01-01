import revise as r
from revise import A,Part,views,Path,C,b
cache={}
for keep in [True,False]:
 r.build(keep)
 d=A.newDocument();models=[]
 for g,seq in r.items.items():
  o=d.addObject('Part::Feature',g)
  o.Shape=C([a for a,c in seq])
  o.addProperty('App::PropertyStringList','Palette').Palette=[c for a,c in seq]
  for i,(a,c) in enumerate(seq):
   if (g,i) not in cache or g in ('Spine','Controller','Blank','Posts','Housings','Elbows','Bends'):
    cache[g,i]=views.mesh(a,c)[2:]
   models.append((g,i,*cache[g,i]))
 d.recompute()
 d.saveAs(str(Path(r.name+'.FCStd').resolve()));A.closeDocument(d.Name)
 print('Saved',r.name,flush=True)
 def shot(tag,angle,scale,omit,dt={}):
  views.items=[(g,i,m+dt.get(g,(0,0,0)),c) for g,i,m,c in models if g not in omit]
  views.render(angle,0,scale).save('/tmp/'+r.name+tag+'.png')
  print('Rendered',r.name,tag,flush=True)
 if keep:shot('closed',(1,.62,.26),3.7,[])
 shot('front',(1,0,0),7,['Base','Crown','Clamps','Door'])
 shot('service',(1,-1.6,.42),4.4,['Base','Crown'],{'Door':(106,0,0),'Clamps':(151,0,0)})
 # Side wall section at the micro-USB axis. Plug is shown inserted.
 clip=b(-11.3,-73,112,.9,60,61)
 views.items=[]
 for g in ['Spine','Controller','Blank']:
  for a,c in r.items[g]:
   if a.BoundBox.intersect(clip.BoundBox):
    for solid in a.common(clip).Solids:views.items.append(views.mesh(solid,c))
 views.items.append(views.mesh(b(-10.85,r.origin-102.5,152.54,1,18,11),'11aa99'))
 views.items.append(views.mesh(b(-10.85,-90,156.04,1,r.origin-12.5,4),'559caa'))
 views.render((1,0,0),0,10).save('/tmp/'+r.name+'section.png')
