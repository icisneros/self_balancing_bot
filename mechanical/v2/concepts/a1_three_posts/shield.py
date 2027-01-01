"""A1-E, installed shield. Local coordinates u,v,w from the v2.3 EAGLE drawing, mm."""
import FreeCAD as A,Part,views,json,math
from pathlib import Path
V=A.Vector
C=Part.makeCompound
B=Part.makeBox
Z=V(0,0,1)
ref=json.loads(Path('board.json').read_text())
P=ref['parts']
holes=ref['holes']
groups={}
navy='1b3650';gold='e4b75c';tin='bacada';black='202938';blue='2f9ed7'
def add(g,a,c=black):groups.setdefault(g,[]).append((a,c))
def box(x,y,z,l,w,h):return B(l,w,h,V(x,y,z))
def rect(x,y,z,l,w,h):return box(x-l/2,y-w/2,z,l,w,h)
def cy(x,y,z,r,h):return Part.makeCylinder(r,h,V(x,y,z))
def poly(points,z,h):
 p=[V(x,y,z) for x,y in points]
 return Part.Face(Part.makePolygon(p+p[:1])).extrude(V(0,0,h))
def hexagon(x,y,z,af,h):
 return poly([(x+af/math.sqrt(3)*math.sin(i*math.pi/3),y+af/math.sqrt(3)*math.cos(i*math.pi/3)) for i in range(6)],z,h)
def at(k):return P[k]['at'][:2]
def pads(k):return list(P[k]['pads'].values())
def placement(a):
 s=a.copy()
 p=A.Placement(V(-14,18.08,93.84),A.Rotation(V(0,-1,0),V(0,0,-1),V(1,0,0),'ZXY'))
 s.Placement=p.multiply(s.Placement)
 return s
def pcb():
 drill=ref['proto']+[p for k in P for p in pads(k)]
 plate=poly(ref['outline'],0,1.6)
 drills=[cy(x,y,-1,d/2,4) for x,y,d,*_ in drill+holes]
 add('PCB',plate.cut(C(drills)),'1267a2')
 for x,y,d,D in drill:
  add('Land',cy(x,y,1.6,D/2,.035).cut(cy(x,y,1.58,d/2,.1)),gold)
 for k in ('J1','J2','MPOWER','SERVO1','SERVO2','PWR','JP2','JP3','D0-7','CN1','U$1'):
  for x,y,d,D in pads(k):
   if k=='U$1' and (y not in (2.54,50.8) or x in [50.8,53.34] and y==2.54):continue
   add('Tails',Part.makeCone(.43,D/2,1.45,V(x,y,-1.45)),tin)
 for k in ['IC1','IC3','U2','Q1','SW1']+[n for n,t in P.items() if t['package'].startswith(('0805','CHIPLED','SOLDERJUMPER'))]:
  x,y=at(k);p=P[k];pack=p['package']
  for i,j,l,w in p['metal']:
   add('SMD',rect(i,j,1.6,l,w,.12),gold if pack.startswith('SOLDER') else tin)
  if k in ('IC1','IC3','U2'):
   w=4.55 if k=='U2' else 5.2
   add('Drivers',rect(x,y,1.72,w,8.9,1.5))
   for i,j,l,f in p['metal']:add('Drivers',rect(i,j,1.72,2*(abs(i-x)-w/2)+.18,f,.39),tin)
   add('Drivers',cy(x-w/2+.65,y+3.6,3.22,.31,.04),'778696')
  elif k=='SW1':
   add('Reset',rect(x,y,1.72,6.6,6,2.45),tin);add('Reset',cy(x,y,4.17,1.65,1))
  elif k=='Q1':add('Protection',rect(x-.7,y,1.72,5.8,6.55,2.2))
  elif not pack.startswith('SOLDER'):
   l,w=(.95,1.75) if p['at'][2]%180 else (1.75,.95)
   add('Passives',rect(x,y,1.72,l,w,.65),'d4a475' if k.startswith('C') else '9bda86' if k=='LED1' else black)
 for k in ['C4','C5','C9']:
  x,y=at(k);add('Cans',rect(x,y,1.6,5.2,5.2,.65))
  add('Cans',cy(x,y,2.25,2.5,5.35),'b7c8d1')
  add('Cans',cy(x,y,7.6,2.45,.06).common(rect(x+2,y,7.58,1.8,5,.1)),navy)
def connectors():
 for k in ['J1','J2','MPOWER']:
  x,y=at(k)
  if k=='MPOWER':t=box(x-3.4,y-3.6,1.65,7,7,9)
  else:t=box(x-3.6,y-9,1.65,7.2,18,9)
  for i,j,*_ in pads(k):
   t=t.cut(cy(i,j,9.15,1.47,2))
   if k=='MPOWER':port=box(i-1.23,j-4,3,2.46,3,3.45)
   else:port=box(i-5 if k=='J1' else i+2,j-1.24,3,3,2.48,3.45)
   t=t.cut(port)
   add('Terminals',cy(i,j,9.15,1.32,1.12).cut(rect(i,j,9.93,.41,3,.45)),tin)
  add('Terminals',t,blue)
 # Approximate tongue on the side of the VM block visible by the screw in photo 2.
 add('Terminals',box(16.65,2,1.65,.397,1.15,9),blue)
 for k in ('SERVO1','SERVO2','PWR'):
  x,y=at(k)
  add('Servo' if k!='PWR' else 'VIN',rect(x,y,1.65,7.62 if k!='PWR' else 5.08,2.54,2.5))
  for u,v,*_ in pads(k):add('Pins',rect(u,v,4.15,.64,.64,5.95),gold)
 # Photo-specific right angle sockets. D0 and A0 are different rows.
 for k in ('JP3','D0-7','JP2','CN1'):
  row=pads(k);xs=[p[0] for p in row];y=row[0][1]
  front=40 if y>10 else -4
  t=box(min(xs)-1.26,front,2.6,len(row)*2.54-.02,y-front-.6,2.8)
  for x in xs:
   t=t.cut(box(x-.65,front-.1,3.35,1.3,2,1.3))
   add('BentPins',rect(x,y,1.64,.64,.64,2.68),tin)
   add('BentPins',box(x-.32,y-.6,3.68,.64,.28,.64),tin)
  add('Sockets',t,'303a49')
 for x,y,*_ in pads('U$1'):
  if y==50.8:add('HeaderSolder',Part.makeCone(.90,.48,.67,V(x,y,1.635)),tin)
def mounts():
 for i,(x,y,d) in enumerate(holes):
  post=hexagon(x,y,-5,4.5,5).cut(cy(x,y,-4,1.25,4.1))
  add('Standoffs',post.fuse(cy(x,y,-10,1.25,5)),gold)
  add('RearNuts',hexagon(x,y,-9.35,5,2).cut(cy(x,y,-10,1.25,4)),tin)
  head=cy(x,y,1.6,1.9,2.5).cut(hexagon(x,y,2.65,2,1.6))
  add('Screws',head.fuse(cy(x,y,-3.4,1.25,5)),tin)
def make():
 pcb();connectors();mounts()
if __name__=='__main__':
 make()
 for g,l in groups.items():
  for i,(a,c) in enumerate(l):
   if not a.isValid():print('invalid',g,i)
 print('built')
