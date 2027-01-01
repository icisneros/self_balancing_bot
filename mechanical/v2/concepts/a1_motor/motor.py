"""Run here with FreeCAD Python and ../../scripts on PYTHONPATH."""
import FreeCAD as A,Part,views,math,json,sys
from pathlib import Path
from frdm_stack import V,box as b
from study import rod,move
from itertools import combinations
C=Part.makeCompound
doc=A.openDocument(str(Path('../a1_ports/A1-E.FCStd').resolve()))
base={o.Name:list(zip(o.Shape.childShapes(),o.Palette)) for o in doc.Objects}
def add(g,a,c):data.setdefault(g,[]).append((a,c))
def local(a):
 if rev:a.rotate(V(-14,-14.71,83.67),V(1,0,0),180);a.translate(V(0,-1.5,-16.5))
 return a
def route(g,pts,r,c):
 pieces=[rod(a,t,r) for a,t in zip(pts,pts[1:])]
 add(g,C(pieces),c)
def bez(a,b,c,d,count=12):
 return [tuple((1-t)**3*q+3*(1-t)**2*t*w+3*t*t*(1-t)*e+t**3*f for q,w,e,f in zip(a,b,c,d)) for t in [j/count for j in range(count+1)]]
def make(turn):
 global data,rev
 rev=turn
 data={g:seq for g,seq in base.items() if g not in ['Spine','Shield','Supports']}
 spine=base['Spine'][0][0].cut(b(-17.35,-71,151.4,14,18,15)).removeSplitter()
 add('Spine',spine,'20354a')
 for g in ['Shield','Supports']:
  for i,(a,c) in enumerate(base[g]):
   if g=='Shield' and i==4:continue
   if g=='Supports' and i==2:a=b(-19,-22,110.34,8,14,2.5)
   add(g,local(a.copy()),c)
 # The bench socket faces both point toward negative board v.
 for u,v,n in [(18.796,50.8,10),(46.99,50.8,8),(27.94,2.54,8),(50.8,2.54,6)]:
  face=-4 if v<10 else 40
  add('Sockets',local(b(-12.4,u-49-1.265,57+face,4.8,n*2.54-.01,v-face+1.25)),'303847')
  for j in range(n):
   add('SocketMouths',local(b(-10.6,u-49+j*2.54-.6,57+face-.06,1.2,1.2,.06)),'0c1923')
 # Logic feeds terminate at the existing J9 bends. I2C terminates at J2.
 for k,(u,face,col,idx) in enumerate([(18.796,40,'428fee',4),(21.336,40,'14bf86',3),(38.1,-4,'ee4852',5),(43.18,-4,'ad78d2',6)]):
  plug=local(b(-11.2,u-49-1.2,57+face-12,2.4,2.4,11.94))
  add('Plugs',plug,'141f2d')
  if not turn:continue
  y=plug.BoundBox.Center.y;z=plug.BoundBox.ZMax
  tip=base['Bends'][idx][0].Solids[-1].Faces[1].CenterOfMass
  x2,y2,z2=tuple(tip)
  if k<2:
   path=[(-10,y,z)]+bez((-10,y,z+.3),(-10,y,z+8),(4,y,81),(9,y,87))
   path+=bez(path[-1],(14,y,93),(15,y-10,97),(16,y-19,99))[1:]
   path+=bez(path[-1],(17,y-27,101),(19,y2-6,107),(21,y2-6,122))[1:]
   path+=bez(path[-1],(22,y2-6,131),(26.21,y2,131),(26.21,y2,z2-3.5))[1:]
  else:
   path=[(-10,y,z)]+[(-10+4*(1-math.cos(t)),y,z+.2+4*math.sin(t)) for t in [j*math.pi/20 for j in range(11)]]
   path+=bez(path[-1],(1,y,z+4),(16,y-2,107),(20,y+1,117))[1:]
   path+=bez(path[-1],(23,y+2,126),(26.21,y2,130),(26.21,y2,z2-3.5))[1:]
  if k==0:path=[(x-3.2*min(1,max(0,(j-11)/12),(len(path)-1-j)/10),y0,z0+4.5*min(1,j/12,(len(path)-1-j)/10)) for j,(x,y0,z0) in enumerate(path)]
  if k==3:path=[(x-3.6*min(1,max(0,(j-17)/8),(len(path)-1-j)/5),y0,z0) for j,(x,y0,z0) in enumerate(path)]
  path+=[(x2+3.5*math.cos(t),y2,z2-3.5+3.5*math.sin(t)) for t in [j*math.pi/20 for j in range(1,11)]]
  route('Wire'+str(idx),path,.75,col)
 if not turn:return
 # M1 and M2 wire exit reservations outside the common five-position block.
 for k in [0,1,3,4]:
  z=93.84-22.86+3.5*(k-2)
  y=18.09-.21
  line=[(-7.3,y,z)]+bez((-7.3,23,z),(-7.3,27,z),(-2,29,z),(1,29,z))
  route('MotorExits',line,1.05,'d46647' if k in [0,3] else '354350')
def check():
 assert data['Spine'][0][0].isValid()
 print('model',rev)
 updated=['Shield','Supports','Sockets','SocketMouths','Plugs','MotorExits','Wire3','Wire4','Wire5','Wire6']
 for g,h in combinations(data,2):
  if g not in updated and h not in updated:continue
  for i,(a,c) in enumerate(data[g]):
   for j,(t,k) in enumerate(data[h]):
    if a.BoundBox.intersect(t.BoundBox):
     if g=='Bends' and h=='Wire'+str(i):continue  # two halves of one wire
     v=a.common(t).Volume
     if v>.001:print(g,i,h,j,round(v,4))
 for g in ['Spine','Controller','Door','Clamps']:
  for i,(a,c) in enumerate(data[g]):
   plug=b(-13.85,-96,152.54,6,42,11)
   if a.BoundBox.intersect(plug.BoundBox) and plug.common(a).Volume>.001:print('USB',g,i)
if __name__=='__main__':
 make(True);check()
