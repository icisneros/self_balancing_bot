import study as s
from study import views,np,Image,ImageDraw,ImageFont,A,Part
for B in (False,True):
 key='AB'[B]
 shapes=s.build(B)
 doc=A.newDocument()
 for g,shape in shapes.items():
  o=doc.addObject('Part::Feature',g);o.Shape=shape
 doc.recompute();doc.saveAs('/tmp/Middle'+key+'.FCStd');A.closeDocument(doc.Name)
 def render(name,angle,offsets={},omit=(),scale=6):
  views.items=[(a,b,m+offsets.get(g,(0,0,0)),c) for g,items in s.meshes.items() if g not in omit for a,b,m,c in items]
  pic=views.render(angle,0,scale)
  pic.save('/tmp/'+key+name+'.png')
 render('closed',(.66,-1,.58))
 if B:
  render('open',(.06,-.34,1.6),{'Upper':(-147,0,0),'Control':(-147,0,0),'Radio':(-147,0,0),'Breaks':(-147,0,0)},['Frame','Lid'])
  render('explode',(1,-.32,.74),{g:(0,-198,0 if g=='Lower' else 88) if g in ('Drive','Power','Lower') else (0,-392,49 if g=='Upper' else 125) if g not in ('Lid','Frame') else (0,-555,0) if g=='Lid' else (0,0,0) for g in shapes})
 else:
  render('open',(.07,-.32,1.6),omit=['Lid'])
  render('explode',(.55,-1,.42),{'Lid':(0,0,228),'Drive':(0,0,126),'Control':(0,0,126),'Power':(0,0,126),'Radio':(0,0,126)})
