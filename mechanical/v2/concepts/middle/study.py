"""Run from here with FreeCAD Python and ../../scripts on PYTHONPATH."""
import FreeCAD as A,Part,views,frdm_stack as f,shield_layout as sh
from frdm_stack import V,box as b,pin
from PIL import Image,ImageDraw,ImageFont
import numpy as np

src=A.openDocument('../../components/NoCarrier.FCStd')
dark='23374a';steel='b4ced8';blue='476e86';mint='13ae9f';gold='e7af4d';red='ea5942'
def move(s,x=0,y=0,z=0):
 s=s.copy();s.translate(V(x,y,z));return s
def rod(a,t,r):
 v=V(*t)-V(*a);return Part.makeCylinder(r,v.Length,V(*a),v)
def roundbox(x,y,z,w,d,h,r=3):
 s=b(x,y,z,w,d,h);return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.ZLength>h-.01])
def add(g,s,c=steel):
 groups.setdefault(g,[]).append(s)
 meshes.setdefault(g,[]).append(views.mesh(s,c))
def posts(g,x,y,z,holes):
 for i,j in holes:
  X,Y=x+i,y+j
  add(g,pin(X,Y,z-11,2.5,11).cut(pin(X,Y,z-12,1.25,14)),gold)
def control(x,y,z):
 g='Control'
 f.BASE=19.25-f.AT;f.TOP=19.25;f.JACK=f.BASE-2.6-f.KT
 # Use the existing board definitions with measured socket height, without GUI.

 code=open(f.__file__).read().split("def verify")[0].split("def model")[1].replace('8.64','8.60')
 exec("def model"+"\n".join(l for l in code.splitlines() if 'o.ViewObject' not in l),f.__dict__)
 d=A.newDocument();f.model(d)
 for group in [d.K64F,d.AGM01]:
  for o in group.Group:
   if o.Name!='Feet':add(g,move(o.Shape,x,y,z),o.Tint)
 posts('Upper',x,y,z,[(i,j) for i in (12.7,67.3) for j in (3.55,49.79)])
 for u,v,n in [(-.174,1.85601,[0,6,7]),(-.174,.998,[8,9]),(1.728,.45374,[3,5,6]),(1.728,1.3565,[0,1])]:
  for k in n:
   sign=1 if u>0 else -1
   i,j=f.ag(u,v+sign*k*.1);i+=x;j+=y
   add(g,b(i-1.2,j+(-13.75 if sign<0 else -1.25),z+27.85,2.4,15,3.5),mint)
   t=z+29.6
   add(g,rod((i,j+sign*13.75,t),(i,j+sign*22,t),.78),gold)
   # Nominal folded return over the housing. Radius 6, wire OD 1.5.
   from math import pi,cos,sin
   r=6
   pts=[(i,j+sign*(22+r*sin(a)),t+r*(1-cos(a))) for a in [pi*k/16 for k in range(17)]]
   for start,end in zip(pts,pts[1:]):add(g,rod(start,end,.75),'eeac44')
 add(g,b(x+84.5,y+38,z+1,2,8,4),red)
 A.closeDocument(d.Name)
def drive(x,y,z):
 for key,s in sh.shield().items():
  s.rotate(V(),V(1,1,1),-120)
  add('Drive',move(s,x,y,z),dict(ShieldPCB='197fc1',Terminals='36b2ef',Caps=steel).get(key,dark))
 for i,j,n in [(3.81,22.86,5),(65.151,14.224,5),(20.45,3.94,2)]:
  for k in range(n):add('Drive',pin(x+i,y+j+3.5*(k-(n-1)/2),z+10.6,1.23,.4))
 posts('Lower',x,y,z,sh.HOLES[1:])
 add('Lower',b(x+27,y+53.34,z-11,14,3,14),gold)
 add('Lower',b(x+27,y+52.24,z+2,14,1.1,1),gold)
 add('Lower',rod((x+13,y-9,z-5),(x+24.5,y-9,z-5),4),'9f5649')
def radio(x,y,z,turn):
 def part(i,j,k,w,d,h,c):
  add('Radio',b(x+j,y+i,z+k,d,w,h) if turn else b(x+i,y+j,z+k,w,d,h),c)
 part(0,0,3,16,38,1.6,'226da0');part(2,6,4.6,12,30,1,'199569');part(3,10,5.6,10,12,1,dark)
 for i in range(6):part(1.3+i*2.54,-5.54,4,1,7,1,gold)
 for i in range(4):part(3,29+i*1.7,5.6,10,.75,.2,gold)
 for i in (0,13):part(i,0,0,3,28,3,blue)
 part(-2,23,6.6,20,3,2,mint)
 for i in (-2,16):part(i,23,0,2,3,6.6,mint)
def power(z):
 s=src.Switch.Shape.copy();s.rotate(V(),V(0,0,1),180)
 add('Power',move(s,27.5,71.0188,z+17-99),red)
 add('Lower',b(16,9,z,24,3,32).cut(b(20,8,z+7,16,5,20)),blue)
 add('Power',rod((48,21,z+7),(70,21,z+7),2.4),red)
 for i in (49,66):add('Lower',b(i,17,z,3,8,10).cut(rod((i-1,21,z+7),(i+4,21,z+7),2.65)),blue)
 add('Power',b(85,15,z+3,17,11,3),'1d9062')
 add('Power',b(90,17,z+6,6,7,3),dark)
 for i in (85,99):add('Lower',b(i,15,z,3,11,3),blue)
 for i in (78,106):add('Power',b(i,14,z+1,6,14,7),gold)
def build(B):
 global groups,meshes
 groups={};meshes={}
 W,D,H=(152,140,114) if B else (212,138,66)
 x,y,z=(39,54,64) if B else (105,50,15)
 base=10 if B else 4
 add('Frame',roundbox(0,0,0,W,D,4),blue)
 add('Frame',b(0,4*B,4,4,D-4*B,H-8),blue)
 wall=b(W-4,4*B,4,4,D-4*B,H-8).cut(b(W-5,y+3.3,z-2.85,6,16,12))
 add('Frame',wall,blue)
 back=b(4,D-4,4,W-8,4,H-8)
 if not B:back=back.cut(b(24,D-5,14,20,6,10)).cut(b(64,D-5,14,16,6,10))
 add('Frame',back,blue)
 if B:
  add('Frame',roundbox(0,0,H-4,W,D,4),blue)
  for g,k in [('Lower',6),('Upper',49)]:
   deck=roundbox(9,5,k,134,128,4,2)
   if g=='Upper':deck=deck.cut(b(50,4,k-1,66,11,6))
   add(g,deck)
   for i in (4,139):
    add('Frame',b(i,4,k-2,9,132,2),dark)
    add('Frame',b(i,4,k+4.6,9,132,2),dark)
   for i in (4,144):add('Frame',b(i,4,k,4,132,4),dark)
  for i in (0,140):add('Lid',b(i,0,4,12,4,106).cut(Part.makeCompound([rod((3 if i==0 else 149,-1,k),(3 if i==0 else 149,1,k),2.4) for k in (16,100)])),mint)
  add('Lid',b(12,0,42,128,4,15),mint)
  add('Lid',b(12,0,94,128,4,16),mint)
  add('Lid',b(12,0,4,128,4,8).cut(b(66,-1,3,17,6,12)).cut(b(104,-1,3,17,6,12)),mint)
  for i in [46,65,84,103,122]:add('Lid',b(i,1,12,4,2,30),blue)
  for i in range(22,140,19):add('Lid',b(i,1,57,4,2,37),blue)
  for i in (3,149):
   for k in (16,100):add('Lid',rod((i,0,k),(i,1,k),2.4),dark)
  for i in (16,124):
   for k in (6,49):add('Lid',b(i,4,k,10,1,3),dark)
  for i in (15,137):
   for k in (6,49):add('Frame',b(i-2,133,k,4,3,4),dark)
  # Recessed split plugs, upper shelf front.
  for i,c in [(55,mint),(88,gold)]:
   for j in (16,28):add('Breaks',b(i,j,53,22,11,10),c)
  radio(16,63,53,False)
 else:
  add('Frame',b(4,6,4,W-8,3,H-8).cut(b(16,5,8,24,6,26)).cut(b(116,5,14,20,6,10)),blue)
  add('Lid',roundbox(0,0,H-4,W,D,4),'8caaba')
  for i in (9,W-9):
   for j in (16,D-10):
    add('Frame',pin(i,j,4,4,H-8),dark)
    add('Lid',pin(i,j,H-.5,3,.5),dark)
  radio(151,16,4,True)
 drive(26,50,base+11);power(base);control(x,y,z)
 plug=b(x+84.5,y+5.8,z+.15,40,11,6)
 shapes={g:Part.makeCompound(ss) for g,ss in groups.items()}
 for g,s in shapes.items():
  for h,t in shapes.items():
   if g<h and s.BoundBox.intersect(t.BoundBox):
    v=sum(a.common(q).Volume for a in groups[g] for q in groups[h] if a.BoundBox.intersect(q.BoundBox))
    assert v<.001,(g,h,v)
  assert all(plug.common(a).Volume<.001 for a in groups[g]),g
 print('USB',W-x-84.5,'roof',H-4-z-31.35)
 if B:
  for gs in [('Upper','Radio','Breaks','Control'),('Lower','Power','Drive')]:
   for g in gs:
    for s in groups[g]:
     bb=s.BoundBox
     sweep=b(bb.XMin,-140,bb.ZMin,bb.XLength,bb.YMax+140,bb.ZLength)
     for t in groups['Frame']:
      if sweep.BoundBox.intersect(t.BoundBox) and sweep.common(t).Volume>.001:raise ValueError((g,bb,t.BoundBox))
 return shapes
