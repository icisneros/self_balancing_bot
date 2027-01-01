"""Mechanical reconstruction from NXP 28163 E. Assembly X is outward."""
import FreeCAD as A,Part,json
from pathlib import Path
from frdm_stack import V,box as b
info=json.loads(Path('controller.json').read_text())
ref=info['components']
def yz(u,v):return (-36.26+25.4*u,118.8194+25.4*v)
def pos(name):return yz(*ref[name]['xy'])
mounts=sorted([yz(u,v) for u,v,d in info['holes'] if d==.125],key=lambda p:(-p[1],p[0]))
T=.062*25.4
face=-14+T
def cyl(x,y,z,r,l):return Part.makeCylinder(r,l,V(x,y,z),V(1,0,0))
def C(seq):return Part.makeCompound(seq)
steel='abbfc9';dark='273042';gold='d5a750'
def board():
 parts=[]
 def put(a,c):parts.append((a,c))
 y,z,Y,Z=yz(*info['bounds'][:2])+yz(*info['bounds'][2:])
 pcb=b(-14,y,z,T,Y-y,Z-z)
 pcb=pcb.makeFillet(info['radius']*25.4,[e for e in pcb.Edges if abs(e.Length-T)<1e-6])
 pcb=pcb.cut(C([cyl(-15,*yz(u,v),d*12.7,4) for u,v,d in info['holes']]))
 put(pcb,'135694')
 tails=[]
 for k in ['J1','J2','J3','J4']:
  pts=[yz(*p) for p in ref[k]['pins']]
  y,z=map(min,zip(*pts))
  margin=1.27 if k in ('J1','J3') else 1.651
  height=float(ref[k]['height'].split('M')[0])
  block=b(face,y-margin,z-1.27,height,(len(pts)//2-1)*2.54+2*margin,5.08)
  put(block.cut(C([b(face+1,Y-.56,Z-.56,height,1.12,1.12) for Y,Z in pts])),dark)
  tails.extend(cyl(-16,Y,Z,.35,2+T) for Y,Z in pts)
 put(C(tails),steel)
 for k in ['J22','J26']:
  y,z=pos(k)
  shell=b(face,y-2.758,z-3.8,2.65,5.91,7.6)
  put(shell.cut(b(face+.32,y-3,z-3.35,2.01,5.4,6.7)),steel)
  put(b(face+1.25,y-2.05,z-2.65,.35,4.45,5.3),dark)
 # ODB J13 placement rectangle. Measured assembled height takes priority.
 y,z=pos('J13')
 y-=.67835*25.4;z-=.53195*25.4
 jack=b(face,y,z,1.0752-face,.87008*25.4,.7139*25.4)
 put(jack.cut(b(face+2,y-.1,z+2.3,9,15,13.5)),steel)
 put(C([b(face+2,y+3,z+4+i*1.27,.35,10,.44) for i in range(8)]),gold)
 put(C([cyl(-16,*yz(*p),.31,2+T) for p in ref['J13']['pins'][:8]]),steel)
 for k in ('SW1','SW2','SW3'):
  y,z=pos(k)
  put(b(face,y-2,z-1.5,1.35,4,3),steel)
  put(cyl(face+1.35,y,z,1.1,.65),'edeeeb')
 for k,w,h in [('U14',14,1.7),('U5',5,1.2),('U13',4,1),('U8',3,1)]:
  y,z=pos(k)
  a=b(face,y-w/2,z-w/2,h,w,w)
  a.rotate(V(face,y,z),V(1,0,0),-ref[k]['rotation'])
  put(a,dark)
 y,z=pos('J15')
 put(b(face,y-.11024*25.4,z-.22621*25.4,1.9,.33445*25.4,.47030*25.4).cut(b(face+.2,y+1,z-5,1.45,13,10)),steel)
 pts=[yz(*p) for p in ref['J9']['pins']]
 y,z=map(min,zip(*pts))
 put(b(face,y-.64,z-.64,1.5,2.55,6.36),dark)
 put(C([b(face+1.5,Y-.2,Z-.2,2.75,.4,.4) for Y,Z in pts]),gold)
 # Unpopulated J21. Both rings remain open for the soldered power lead.
 y,z=pos('J21')
 for zz in (z,z-2.54):
  put(cyl(face,y,zz,.91,.035).cut(cyl(face-.1,y,zz,.508,.3)),gold)
 return parts
