"""Single-plane studies. Run from this directory with FreeCAD Python and ../../scripts:../middle on PYTHONPATH."""
import study as s, FreeCAD as A, Part,views,math,json,sys
from study import V,b,move,rod,pin
from pathlib import Path
d=A.openDocument(str(Path('../../assembly/B2_Service.FCStd').resolve()))
C=Part.makeCompound
def put(g,a,c):
 data.setdefault(g,[]).append((a,c))
def slab(z,h):return b(-50,-100,z,110,200,h)
def crop(a,z,h):return a.common(slab(z,h))
def pose(y,z,angle,x=-14):
 return A.Placement(V(x,y,z),A.Rotation(V(1,0,0),angle).multiply(A.Rotation(V(1,1,1),120)))
def at(a,p):
 a=a.copy();a.Placement=p.multiply(a.Placement);return a
def side(a,h,shift):
 return crop(a,30,h-30).fuse(move(crop(a,h,165-h),z=shift))
def field(x,z,w,h,r):
 a=b(x,-w/2,z,nose-x,w,h)
 return a.makeFillet(r,[e for e in a.Edges if e.BoundBox.XLength>nose-.01-x])
def casing():
 # Retain both B2 joint bands. Replace tray features and obsolete port.
 a=d.Frame.Shape
 cut=72 if n==2 else 123
 a=side(a,cut,delta).fuse(b(-22,-60,cut,34,120,delta).fuse(b(-14,-68,cut,26,136,delta)).fuse(C([pin(-14,i,cut,8,delta) for i in [-60,60]])).cut(b(-19,-55,cut,40,110,delta)))
 a=a.cut(b(-30,-54,37,45,108,top-36)).fuse(b(-22,-54,38,3,108,top-38))
 # Renew left web away from both screw seats
 a=a.fuse(b(-18,-66,68,30,11,top-86))
 a=a.cut(b(8.6,-60.5,73.7+(delta if n==2 else 0),4,4,24.6))
 a=a.cut(b(-16.85,-72,kz+34.04,12,20,16)).removeSplitter()
 put('Spine',a,'1e3047')
 old=d.SeatedCover.Shape
 edges=side(old,72,delta).common(C([b(0,j,30,40,20,top) for j in (-75,55)]))
 for j in (-68,55):
  band=b(12,j,72,14,13,delta)
  band=band.makeFillet(8,[e for e in band.Edges if e.BoundBox.ZLength>delta-.1 and e.CenterOfMass.x>25 and abs(e.CenterOfMass.y)>67])
  edges=edges.fuse(band)
 # original locating tabs move with upper section if the frame was extended below
 if n!=2:
  edges=edges.cut(b(7,-72,71,5,144,top-80)).fuse(old.common(b(7,-72,72,5,144,40)))
 cover=edges.fuse(b(23,-55,38.3,3,110,top-38.6))
 pad=field(25,41,105,top-44,9)
 pad=pad.makeFillet(4,[e for e in pad.Edges if e.BoundBox.XMin>nose-.01])
 pocket=move(field(12,44,99,top-50,6),x=-3)
 cover=cover.fuse(pad).cut(pocket).removeSplitter()
 face=cover.common(b(nose-1,-60,35,4,120,top))
 put('Door',cover.cut(face),'83cbb9');put('Door',face,'b4e3d5')
 for o in d.Objects:
  if not hasattr(o,'Tint') or o.Module in ('Carrier','TrayClamps','Routing','Skin') or o.Name=='Frame':continue
  dz=0
  if o.Module in ('Cell','Crown','Strap','Hatch','HatchClamps','UpperJoint'):dz=delta;g='Crown'
  elif o.Module=='Clamps':g='Clamps';dz=delta if o.Shape.BoundBox.ZMin>90 else 0
  elif o.Module=='Structure':g='Switch';dz=delta if n==2 else 0
  else:g='Base'
  put(g,move(o.Shape,z=dz),o.Tint)
def fit():
 # Use the prior model as a library. Rebuild stand-offs in the shorter kit size.
 def posts(g,x,y,z,holes):
  for i,j in holes:s.add(g,pin(i,j,-5,2.45,5).cut(pin(i,j,-6,1.25,7)),s.gold)
 s.posts=posts
 s.add=lambda g,a,c=s.steel:parts.setdefault(g,[]).append((a,c))
 parts={}
 s.control(0,0,0);s.drive(0,0,0);s.radio(0,0,0,False);s.power(0)
 ctrl=pose(40,kz+53.34,180)
 drive=[None,pose(-49,57,0),pose(20,193,180),pose(10,46,90)][n]
 for g,p,group in [('Control',ctrl,'K64F'),('Upper',ctrl,'Posts'),('Drive',drive,'Shield'),('Lower',drive,'Supports'),('Radio',pose(24,[0,68,148,76][n],0,-19),'Radio')]:
  for i,(a,c) in enumerate(parts[g]):
   if g=='Lower':
    if i>=5:continue
    if i==2:a=b(27,53.34,-5,14,3,8)
    if i==4:a=move(a,z=4.5)
   if g=='Control' and c in (s.mint,s.gold,'eeac44') and a.BoundBox.ZMin>27:
    if n==1:
     if c!=s.mint:continue
     q=a.BoundBox;xx=q.Center.x;yy=q.YMin+1.25 if q.YMin>20 else q.YMax-1.25
     put('Jumpers',at(b(xx-1.2,yy-1.2,27.85,2.4,2.4,12),p),s.mint)
     path=[(xx,yy+(1 if yy<20 else -1)*6*(1-math.cos(j*math.pi/16)),39.85+6*math.sin(j*math.pi/16)) for j in range(9)]
     for u,v in zip(path,path[1:]):put('Jumpers',at(rod(u,v,.75),p),s.gold)
     continue
    put('Jumpers',at(a,p),c);continue
   put(group,at(a,p),c)
 for g,inds,y,z in [('Power',[1],-48,top-8),('Lower',[6,7],-48,top-8),('Power',[2,3,4,5],-78 if n!=3 else -121,[0,47,52,201][n]),('Lower',[8,9],-78 if n!=3 else -121,[0,47,52,201][n])]:
  for i in inds:
   a,c=parts[g][i];y0=y-33 if n==2 and y==-48 else y;put('Power',at(a,pose(y0,z-(21 if y==-48 else 20),0,-19)),c)
 return at(b(84.5,5.8,.15,42,11,6),ctrl)
def check():
 print('CASE',n,flush=True)
 for g in ('Spine','Door'):
  print(g,[(a.isValid(),len(a.Solids)) for a,c in data[g]])
 for g,items in data.items():
  for h,other in data.items():
   if g>=h or {g,h}<={'Base','Crown','Clamps','Switch'}:continue
   for i,(a,c) in enumerate(items):
    for j,(t,k) in enumerate(other):
     if a.BoundBox.intersect(t.BoundBox):
      v=a.common(t).Volume
      if v>.001:print('COLLISION',g,i,h,j,round(v,3),flush=True)
  for i,(a,c) in enumerate(items):
   if plug.BoundBox.intersect(a.BoundBox) and plug.common(a).Volume>.001:print('PLUG',g,i)
def save():
 doc=A.newDocument()
 for g,items in data.items():
  o=doc.addObject('Part::Feature',g);o.Shape=C([a for a,c in items])
 doc.recompute();doc.saveAs(str(Path(f'A{n}.FCStd').resolve()));A.closeDocument(doc.Name)
def render():
 models=[]
 for g,items in data.items():
  for i,(a,c) in enumerate(items):
   if g in ('Base','Crown') and (g,i) in cache:
    m,col=cache[g,i];m=m+[0,0,delta if g=='Crown' else 0]
   else:
    _,_,m,col=views.mesh(a,c)
    if g in ('Base','Crown'):cache[g,i]=(m-[0,0,delta if g=='Crown' else 0],col)
   models.append((g,i,m,col))
 for name,angle,scale in [('front',(1,0,0),4),('closed',(1,-.56,.28),3.6),('detail',(1,-.16,.08),6)]:
  views.items=[a for a in models if not (name!='closed' and a[0] in ('Door','Clamps')) and not(name=='detail' and a[0] in ('Base','Crown'))]
  views.render(angle,0,scale).save(f'/tmp/u{n}{name}.png')
  print('Rendered',n,name,flush=True)
cache={}
for n,kz,top in [(1,119,188),(2,74,210),(3,125,212)]:
 nose=39 if n==1 else 35;data={};delta=top-142
 casing();plug=fit()
 if 'render' in sys.argv:save();render()
 elif 'save' in sys.argv:save()
 else:check()
