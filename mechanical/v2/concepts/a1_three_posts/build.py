from shield import *
import sys
from itertools import combinations
make()
src=A.openDocument(str(Path('../a1_radio/A1-E-Radio.FCStd').resolve()))
stay={o.Name:list(zip(o.Shape.childShapes(),o.Palette)) for o in src.Objects if o.Name not in ['Shield','Sockets','SocketMouths','Supports','Spine']}
stay['VMcapacitor']=[(src.Supports.Shape.childShapes()[4],'9d5845')]
frame=src.Spine.Shape.childShapes()[0]
for x,y,d in holes:
 frame=frame.cut(placement(cy(x,y,-9,1.45,5))).cut(placement(cy(x,y,-9,4,1.65)))
assert frame.isValid() and len(frame.Solids)==1
stay['Spine']=[(frame,'20354a')]
installed={g:[(placement(a),c) for a,c in seq] for g,seq in groups.items()}
def check():
 results=[];errors=[]
 def test(a,b,g,h):
  if a.BoundBox.intersect(b.BoundBox):
   v=a.common(b).Volume
   if v>.001:
    print('collision',g,h,round(v,4),flush=True)
    errors.append([g,h,v])
 obstacles=[(g,a) for g,items in groups.items() if g not in ('Screws','Standoffs','RearNuts','PCB') for a,c in items]
 for i,(x,y,d) in enumerate(holes):
  def nearest(obj,things):
   return min((round(obj.distToShape(a)[0],4),g) for g,a in things if a.BoundBox.XMin<x+12 and a.BoundBox.XMax>x-12 and a.BoundBox.YMin<y+12 and a.BoundBox.YMax>y-12)
  near=[(g,a) for g,a in obstacles if g!='Tails']
  head=cy(x,y,1.6,1.9,2.5)
  path=cy(x,y,1.6,1.9,32)
  tool=hexagon(x,y,2.65,2,55)
  for g,items in stay.items():
   if g in ("Door","Clamps"):continue
   for a,c in items:
    test(placement(tool),a,'driver'+str(i),g)
    test(placement(path),a,'insertion'+str(i),g)
  results.append(dict(hole=[x,y],rear_YZ=[round(18.08-x,3),round(93.84-y,3)],head=nearest(head,near),approach=nearest(path,near),key=nearest(tool,near),post=nearest(groups['Standoffs'][i][0],[(g,a) for g,a in obstacles if g=='Tails']),trial45=nearest(cy(x,y,1.6,2.25,2.5),near)))
 print(results,flush=True)
 for g,seq in installed.items():
  for i,(a,c) in enumerate(seq):
   for h,others in stay.items():
    for j,(b,k) in enumerate(others):test(a,b,g+str(i),h+str(j))
 for g,h in combinations(groups,2):
  if 'PCB' in (g,h):continue
  for i,(a,c) in enumerate(groups[g]):
   for j,(b,k) in enumerate(groups[h]):test(a,b,g+str(i),h+str(j))
 Path('checks.json').write_text(json.dumps(dict(clearances=results,collisions=errors),indent=2)+'\n')
def save(label,collection):
 d=A.newDocument()
 for g,items in collection.items():
  o=d.addObject('Part::Feature',g)
  o.Shape=C([a for a,c in items])
  o.addProperty('App::PropertyStringList','Palette').Palette=[c for a,c in items]
 d.recompute();d.saveAs(str(Path(label+'.FCStd').resolve()));A.closeDocument(d.Name)
if __name__=='__main__':
 if 'save' in sys.argv:
  only={g:v for g,v in groups.items() if g not in ['Standoffs','Screws','RearNuts']}
  save('Shield23',only)
  save('A1-E-3',dict(stay,**installed))
  Part.export([o for o in A.openDocument(str(Path('Shield23.FCStd').resolve())).Objects],str(Path('Shield23.step').resolve()))
 else:check()
