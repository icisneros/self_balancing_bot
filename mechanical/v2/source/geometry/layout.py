"""Upright electronics and support geometry."""
import FreeCAD as A,Part,frdm_stack as f,shield_layout as sh
from frdm_stack import V,box as b,pin
dark='23374a';steel='b4ced8';blue='476e86';mint='13ae9f';gold='e7af4d';red='ea5942'
def move(s,x=0,y=0,z=0):
 s=s.copy();s.translate(V(x,y,z));return s
def rod(a,t,r):
 v=V(*t)-V(*a);return Part.makeCylinder(r,v.Length,V(*a),v)
def roundbox(x,y,z,w,d,h,r=3):
 s=b(x,y,z,w,d,h);return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.ZLength>h-.01])
parts={}
def add(g,a,c=steel):
 parts.setdefault(g,[]).append((a,c))
def posts(g,x,y,z,holes):
 for i,j in holes:add(g,pin(i,j,-5,2.45,5).cut(pin(i,j,-6,1.25,7)),gold)
def control(x,y,z):
 g='Control'
 f.BASE=19.25-f.AT;f.TOP=19.25;f.JACK=f.BASE-2.6-f.KT
 # Use the existing board definitions with measured socket height, without GUI.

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
def radio(x,y,z):
 def part(i,j,k,w,d,h,c):
  add('Radio',b(x+i,y+j,z+k,w,d,h),c)
 part(0,0,3,16,38,1.6,'226da0');part(2,6,4.6,12,30,1,'199569');part(3,10,5.6,10,12,1,dark)
 for i in range(6):part(1.3+i*2.54,-5.54,4,1,7,1,gold)
 for i in range(4):part(3,29+i*1.7,5.6,10,.75,.2,gold)
 for i in (0,13):part(i,0,0,3,28,3,blue)
 part(-2,23,6.6,20,3,2,mint)
 for i in (-2,16):part(i,23,0,2,3,6.6,mint)
def power(z):
 add('Lower',b(16,9,z,24,3,32).cut(b(20,8,z+7,16,5,20)),blue)
 add('Power',rod((48,21,z+7),(70,21,z+7),2.4),red)
 for i in (49,66):add('Lower',b(i,17,z,3,8,10).cut(rod((i-1,21,z+7),(i+4,21,z+7),2.65)),blue)
 add('Power',b(85,15,z+3,17,11,3),'1d9062')
 add('Power',b(90,17,z+6,6,7,3),dark)
 for i in (85,99):add('Lower',b(i,15,z,3,11,3),blue)
 for i in (78,106):add('Power',b(i,14,z+1,6,14,7),gold)
