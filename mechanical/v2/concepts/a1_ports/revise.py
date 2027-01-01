"""Build A1-E and A1-N against the saved A1 and B2 solids. Units mm."""
import FreeCAD as A,Part,views,sys,math,json
from pathlib import Path
from frdm_stack import V,box as b,ag
from study import move,rod
C=Part.makeCompound
old=A.openDocument(str(Path('../upright/A1.FCStd').resolve()))
b2=A.openDocument(str(Path('../../assembly/B2_Service.FCStd').resolve()))
def parts(g):return old.getObject(g).Shape.childShapes()
def add(g,a,c):items.setdefault(g,[]).append((a,c))
def field(x,z,w,h,r):
 a=b(x,-w/2,z,31-x,w,h)
 return a.makeFillet(r,[e for e in a.Edges if e.BoundBox.XLength>30.99-x])
def shell():
 # Reinstall the B2 right side switch cutouts 46 higher. Retain A1 keys.
 a=parts('Spine')[0]
 region=b(-30,54.8,71,43,20,98)
 band=b2.Frame.Shape.common(b(-30,54.8,71,43,20,52))
 band=band.fuse(b(8.6,56.5,73.7,3.4,4,24.6)).removeSplitter()
 blank=b2.Frame.Shape.common(b(-30,54.8,70,43,20,1))
 ext=blank.Faces
 web=next(f for f in ext if f.BoundBox.ZMin>70.99).extrude(V(0,0,46))
 a=a.cut(region).fuse(web).fuse(move(band,z=46)).cut(b(8.6,56.5,73.7,4,4,24.6))
 # Restore A1's J26 slot before opening a front-loading side pocket.
 a=a.fuse(b(-16.85,-67.45,153.04,12,12.45,16))
 # restore curved exterior at the former window
 stock=b(-22,-68,152,34,13,19)
 stock=stock.makeFillet(8,[e for e in stock.Edges if e.BoundBox.ZLength>18 and e.CenterOfMass.x<-21 and e.CenterOfMass.y<-67])
 a=a.fuse(stock)
 if eth:a=a.cut(b(-14,-65,133.4,27,11,18.9))
 else:
  a=a.cut(b(-15.4,-63.3,114.5,29,9,56.3))
  a=a.cut(b(-14,-65,121.5,27,11,11.7))
  a=a.cut(b(-14,-65,152.9,27,11,10.3))
 a=a.cut(b(-16.85,-73,151.4 if eth else 150.04,12,19,13.28 if eth else 16)).removeSplitter()
 add('Spine',a,'20354a')
 # Use original outer rails, keys, countersinks. Lower the central field by 8.
 rails=C(parts('Door')).common(C([b(0,y,30,50,20,170) for y in (-75,55)]))
 cover=b(23,-55,38.3,3,110,149.4)
 for r in rails.Solids:cover=cover.fuse(r)
 pad=field(25,41,105,144,9)
 pad=pad.makeFillet(3.5,[e for e in pad.Edges if e.BoundBox.XMin>30.99])
 cover=cover.fuse(pad).cut(move(field(12,44,99,138,6),x=-3)).removeSplitter()
 face=cover.common(b(30,-60,35,4,120,160))
 add('Door',cover.cut(face),'83cbb9');add('Door',face,'b4e3d5')
 for a in parts('Switch'):add('Switch',move(a,z=46),'d54831' if a.BoundBox.YMin<44 else '44586b')
def controls():
 for i,a in enumerate(parts('K64F')):
  if i in (19,20) and not eth:continue
  if i==53:continue
  c={4:'165591',25:'eb7624',19:'bacbd7',15:'bacbd7',17:'bacbd7',26:'d8af57'}.get(i,'dfad53' if i>=35 else '263345')
  add('Controller',move(a,y=dy,z=-3),c)
 # J22 insulating plug seated in bezel
 add('Blank',b(-13,origin-85,123.34,4,.5,8),'e25440')
 for a in parts('Posts'):add('Posts',move(a,y=dy,z=-3),'dfa647')
 # Opposed 90 degree adapters over AGM01, normal wire departure after bend
 for u,v,ks in [(-.174,1.85601,[0,6,7]),(-.174,.998,[8,9]),(1.728,.45374,[3,5]),(1.728,1.35650,[0,1])]:
  for k in ks:
   sign=1 if u>0 else -1
   h,l=ag(u,v+sign*k*.1)
   y,z=origin-h,169.34-l
   add('Elbows',b(13.85,y-1.18,z-1.18,2.54,2.36,2.36),'eab453')
   add('Elbows',b(16.39,y-.32,z-.32,.64,.64,.64),'eab453')
   add('Elbows',b(16.39,y-.32,min(z+sign*.32,z+sign*3),.64,.64,2.68),'eab453')
   add('Housings',b(15.51,y-1.2,min(z+sign*3,z+sign*15),2.4,2.4,12),'15b6a6')
   path=[(16.71,y,z+sign*15)]+[(16.71+6*(1-math.cos(j*math.pi/16)),y,z+sign*(15.3+6*math.sin(j*math.pi/16))) for j in range(9)]
   add('Bends',C([rod(a,t,.75) for a,t in zip(path,path[1:])]),'efad45')
def power():
 for i,a in enumerate(parts('Power')):
  if i<3:add('Fuse',move(a,y=16,z=-2),'e64d39' if i==0 else '59869e')
  elif i in (3,4,7,8):
   a.rotate(V(0,15.5,47.5),V(1,0,0),90)
   add('Regulator',move(a,y=25,z=77),'259c62' if i==3 else '25364a' if i==4 else '7896a2')
 # Proposed F1 jumper from the insulated end to the near rocker blade.
 line=[(-12,38,178),(-12,43,178),(-10,46,176),(-6,46,172),(-2,42,168),(-.5,37,162),(-.5,35,157),(-.5,35,150),(-.5,37,146),(-.5,40,145),(-.5,43.0968,145)]
 add('FuseLead',C([rod(a,t,1.15) for a,t in zip(line,line[1:])]),'ed7055')
 # removable band reservation across U1
 add('Regulator',b(-19,33,123,10,15,3).cut(b(-20,34,122,10.5,13,5)),'8db4bd')
 for g in ['Base','Crown','Clamps','Radio','Shield','Supports']:
  for i,a in enumerate(parts(g)):
   c='d4a452'
   if g=='Shield':c=['157fc0','38aeee','b0cad2'] [i] if i<3 else '283647' if i<8 else 'b1c9d8'
   if g=='Radio':c=['2666a1','209675','233448'][i] if i<3 else 'daa44e' if i<13 else '24aba1'
   if g=='Supports' and i==4:c='9d5845'
   if g in ['Base','Crown','Clamps']:c=tints[g][i]
   add(g,a,c)
tints={'Base':[],'Crown':[],'Clamps':[]}
for o in b2.Objects:
 if hasattr(o,'Tint') and o.Module not in ('Carrier','TrayClamps','Routing','Skin','Structure'):
  tints['Crown' if o.Module in ('Cell','Crown','Strap','Hatch','HatchClamps','UpperJoint') else 'Clamps' if o.Module=='Clamps' else 'Base'].append(o.Tint)
def check():
 print(name)
 for g in ['Spine','Door','Regulator','Fuse']:
  print(g,[(a.isValid(),len(a.Solids),str(a.BoundBox)) for a,c in items[g]])
 plug=b(-13.85,origin-84.5-42,152.54,6,42,11)
 # Conservative sweep of component boxes for +X controller removal.
 for i,(a,c) in enumerate(items['Controller']+items['Blank']):
  q=a.BoundBox
  sweep=b(q.XMin,q.YMin,q.ZMin,45-q.XMin,q.YLength,q.ZLength)
  for h in ('Spine','Clamps','Switch','Fuse','FuseLead','Regulator','Radio','Shield','Supports'):
   if h=='Clamps':continue
   for j,(t,_) in enumerate(items[h]):
    if sweep.BoundBox.intersect(t.BoundBox) and sweep.common(t).Volume>.001: print('SWEEP',i,h,j)
 for g,seq in items.items():
  for i,(a,c) in enumerate(seq):
   if plug.BoundBox.intersect(a.BoundBox) and plug.common(a).Volume>.001:print('plug',g,i)
   for h,other in items.items():
    if {g,h}=={'Base','Spine'} and not eth:continue
    if {g,h}=={'Crown','Spine'} and not eth:continue
    if g>=h or {g,h}<=set(['Crown','Base','Clamps','Radio','Shield','Supports']):continue
    for j,(t,k) in enumerate(other):
     if not a.BoundBox.intersect(t.BoundBox):continue
     vol=a.common(t).Volume
     if vol>.001:print('overlap',g,i,h,j,vol,flush=True)
def build(keep):
 global eth,items,dy,origin,name
 eth=keep;items={};origin=30.5 if eth else 20.5;dy=origin-40;name='A1-E' if eth else 'A1-N'
 shell();controls();power()
if __name__=='__main__':
 for keep in [True,False]:build(keep);check()
