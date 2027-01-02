"""A1-E chassis assembly. Dimensions in mm."""
import FreeCAD as A,Part,views,json,math
from pathlib import Path
from frdm_stack import box as b,V
C=Part.makeCompound
holes=json.loads(Path('shield.json').read_text())['holes']
X=V(1,0,0);Y=V(0,1,0)
def shift(a,x=0,y=0,z=0):
 t=a.copy();t.translate(V(x,y,z));return t
def shaft(x,y,z,r,l):return Part.makeCylinder(r,l,V(x,y,z),X)
def across(x,y,z,r,l):return Part.makeCylinder(r,l,V(x,y,z),Y)
def hexX(x,y,z,af,l):
 pts=[V(x,y+af/math.sqrt(3)*math.sin(i*math.pi/3),z+af/math.sqrt(3)*math.cos(i*math.pi/3)) for i in range(6)]
 return Part.Face(Part.makePolygon(pts+pts[:1])).extrude(V(l,0,0))
def union(seq):return seq[0].fuse(seq[1:]).removeSplitter()
def load(path):return A.openDocument(str(Path(path).resolve()))
src=load('mounts.FCStd')
bat=load('battery.FCStd')
orig={o.Name:list(zip(o.Shape.childShapes(),o.Palette)) for o in src.Objects}
data=orig.copy()
teal='19998d';gold='ddac5b';steel='afc6ce';dark='283c53';coral='da603c';cyan='85ccbd'
def add(g,s,c=teal):data.setdefault(g,[]).append((s,c))
def item(g,i=0):return orig[g][i][0]
def remove(*gs):
 for g in gs:data.pop(g)
def compound(g):return C([a for a,c in data[g]])
def bounds(g):return compound(g).BoundBox
spine=item('Spine')
door=union([a for a,c in orig['Door']])
boss=[];cuts=[]
import bucket
data['Base']=orig['Base'].copy()
for i,shape in [(16,bucket.housing(item('Base',16))),(6,bucket.plate(-1)),(7,bucket.plate(1))]:
 data['Base'][i]=(shape,orig['Base'][i][1])
# Keep board, harness and tool calculations in their original construction
# coordinates. The drive axis coincides with the shell mid-plane.
data['Base']=[(shift(s,x=bucket.JOINT_SHIFT if 8<=i<16 else bucket.AXLE_X),color)
              for i,(s,color) in enumerate(data['Base'])]
def installed(shape):
 return shift(shape,x=-bucket.AXLE_X)
import compact as rev
spine,door=rev.shell(spine,door,data,shift)
remove('Spine','Door','Blank','Posts','Servo','Screws','Radio','Fuse','VMcapacitor','Regulator','Crown')
# Unpopulated SERVO1/2. Preserve plated holes, prototyping pads and PWR jumper.
data['Tails']=[e for i,e in enumerate(orig['Tails']) if i not in range(12,18)]
data['Pins']=orig['Pins'][6:]
import controller as k64
data['AGM01']=orig['Controller'][21:]
data['Controller']=k64.board()
def screw25(group,y,z,diameter,offset=0):
 # Kit trial. Total underhead length 5, 0.25 insulating washer.
 head=shaft(-12.15,y,z,diameter/2,1.75).cut(hexX(-11.65,y,z,1.5,1.4))
 add(group,shift(head.fuse(shaft(-17.15,y,z,1.25,5)),x=offset),steel)
 add(group+'Washers',shaft(-12.4+offset,y,z,diameter/2,.25).cut(shaft(-13,y,z,1.34,1)),cyan)
for u,v,_ in holes:screw25('ShieldScrews',18.08-u,93.84-v,4.5)
for y,z in k64.mounts:
 cuts.extend([shaft(-23,y,z,1.45,5),shaft(-23,y,z,4,1.65)])
 add('ControlPosts',shift(item('Standoffs'),y=y-2.84,z=z-43.04),gold)
 add('ControlNuts',shift(item('RearNuts'),y=y-2.84,z=z-43.04),steel)
 screw25('ControlScrews',y,z,4.5,k64.T-1.6)
# Extend only the inner 2.5 mm of the front-loaded J13 relief.
limit=rev.RJ_LIMIT
cuts.append(b(-14,limit,132.7,27,-54-limit,20.2))
# Insulated stop directly behind live USB inlet J22. Cannot be lost on removal.
boss.append(b(-13.3,-55.4,123.2,4.8,.95,8.3))
# Rev 13 HC-05 bridge adapted to upside-down module. Two M3 x12 front screws.
for a,c in orig['Radio'][:13]:add('HC05',shift(a,y=-4),c)
for g in ['PlugAllowance','BendAllowance']:data[g]=[(shift(a,y=-4),c) for a,c in orig[g]]
for y in (31,44):
 boss.append(b(-19.2,y,61,3.2,3,28))
 # Positive end fences. Upper pair behind the plug plane.
 boss.extend([b(-19.2,y,48.8,4.8,3,1.95),b(-19.2,y,89.25,3,3,1.9)])
bridge=[b(-11.6,28,80.5,2.4,22,5)]
for y,s in [(26.8,1),(51.2,-1)]:
 z=84
 foot=shaft(-19,y,z,3.72,6)
 neck=b(-19,27.2 if s==1 else 47.25,66,6,3.55,21)
 # Lips cover 1.25 mm of the PCB edge on the front. Contact restricted to margins.
 lip=b(-14.25,30.4 if s==1 else 45.75,66,5.05,1.85,20)
 web=b(-13.3,30.1 if s==1 else 47.3,66,4.1,.6,20)
 bridge.extend([foot,neck,lip,web])
 cuts.append(shaft(-23,y,z,1.77,5))
 screw=shaft(-25,y,z,1.5,12).fuse(shaft(-13,y,z,2.85,1.8)).cut(hexX(-12.45,y,z,2,1.4))
 add('KeeperBolts',screw,gold)
 add('KeeperNuts',hexX(-24.4,y,z,5.5,2.4).cut(shaft(-25,y,z,1.53,4)),steel)
# Fork the motor-side leg above the exit lane. A narrow finger bears on the PCB edge.
clip=union(bridge).cut(b(-20,21,60,14,9.85,20.3))
for y in (29.25,47.25):
 boss.append(b(-19.2,y,55,5.3,1.5,5))
for y in (26.8,51.2):
 clip=clip.cut(shaft(-20,y,84,1.72,12)).cut(shaft(-13,y,84,3.06,6))
# Flat on outer foot for 0.65 clearance to return wall.
clip=clip.cut(b(-21,54.35,65,15,5,26))
add('RadioBridge',clip.removeSplitter())
# Bands around the wall pass through paired slots. Center portion of strap follows circular bodies.
def band(g,x,y,z,r,w,t=.7):
 # Hollow U with semicircular nose; wraps behind wall. Lock is outside.
 outer=b(-22-t,y-w/2,z-r-t,x+22+t,w,2*r+2*t).fuse(across(x,y-w/2,z,r+t,w))
 inner=b(-22,y-w/2-1,z-r,x+22,w+2,2*r).fuse(across(x,y-w/2-1,z,r,w+2))
 add(g,outer.cut(inner).removeSplitter(),'e7ad4f')
 for v in (z-r-t,z+r):cuts.append(b(-23,y-w/2-.35,v-.28,6,w+.7,t+.56))
 add(g,b(-25.7,y-w/2-.5,z-1.65,3, w+1,3.3),dark)
def saddle(x,y,z,r,w):
 return b(-19.2,y,z-r-.85,x+19.2,w,2*r+1.7).cut(across(x,y-1,z,r+.1,w+2))
fuse_base,fuse_cut=len(boss),len(cuts)
add('FuseSleeve',item('Fuse'),coral)
for y in (19.8,34.2):
 # Tie acts on insulation clear of the fuse body. Paired shoulders avoid band slots.
 band('FuseTies',-12,y,178,2.4,2.5)
 for start in [y-3.25,y+1.75]:boss.append(saddle(-12,start,178,2.4,1.5))
 boss.append(b(-19.2,y-1.25,177,4.8,2.5,2))
boss[fuse_base:]=[rev.upright(t) for t in boss[fuse_base:]]
cuts[fuse_cut:]=[rev.upright(t) for t in cuts[fuse_cut:]]
for g in ('FuseSleeve','FuseTies'):
 data[g]=[(rev.upright(t),c) for t,c in data[g]]
data['FuseLead']=[(rev.lead(),'d75839')]
cap_start,slot_start=len(boss),len(cuts)
# C1 lies across the bay with the lead end at +Y.
add('VMCap',shift(item('VMcapacitor'),x=2),'995040')
for y in (-6.15,1.55):boss.append(saddle(-12.5,y,102.84,4,3.25))
boss.append(b(-19.2,-8.7,99.1,7.8,2,7.5))
boss.append(b(-19.2,5.4,100.9,4.6,1.7,3.9))
band('CapTie',-12.5,-.67,102.84,4,3)
cap_supports,cap_slots=boss[cap_start:],cuts[slot_start:]
del boss[cap_start:],cuts[slot_start:]
u1_base=len(boss)
from pololu import build
data['Regulator']=build(b,shaft,union)
# Header projects toward the door. Allow for an insulated 4-way housing and lead exit.
plug=b(-12.44,35.25,129.985,14,10.5,3).cut(compound('Regulator'))
add('U1PlugSpace',plug,'91bcc2')
for y in (35.5,43.0):
 boss.append(b(-19.2,y,117.5,3.2,2.5,12))
for y in (33.0,46.6):
 for z in (117,127):
  boss.append(b(-19.2,y,z,5.3,1.4,4))
for y in (35.5,43):
 for z in (114.45,133.15):
  if z<115:
   if y>40:boss.append(b(-19.2,44.5,114.45,5.6,1.9,1.4))
  else:boss.append(b(-19.2,y,z,5.6,2.5,1.4))
# Positive stops on the spine limit clamp travel. Narrow lips overlap PCB edge.
arch=union([b(-12.3,33.2,122,2,14.6,5)]+
 [b(-19,y,122,7,1.1,5) for y in (33.2,46.7)]+
 [b(-14.82,y,122,2.72,2.07,5) for y in (33.2,45.73)])
add('BuckBridge',arch)
buck_start=len(cuts)
for y in (32.2,48.8):cuts.append(b(-23,y-.7,122.6,6,1.4,3.8))
add('BuckTie',b(-22.7,31.85,123,13.1,17.3,3).cut(b(-22,32.55,122,11.7,15.9,5)),gold)
add('BuckTie',b(-25.7,38.5,122.5,3,4,4),dark)
from fixtures import finish
u1_end=len(boss)
buck_slots=cuts[buck_start:]
del cuts[buck_start:]
finish(boss,cuts,data,shift,V,cap_supports,cap_slots,buck_slots)
def lower_u1(t):return shift(t,y=rev.U1_Y,z=rev.U1_Z)
for g in ('Regulator','U1PlugSpace','BuckBridge','BuckTie'):
 data[g]=[(lower_u1(t),c) for t,c in data[g]]
boss[u1_base:u1_end]=[lower_u1(t) for t in boss[u1_base:u1_end]]
cuts[-2:]=[lower_u1(t) for t in cuts[-2:]]
arch=compound('BuckBridge')
vm_station=(-8,104)
# Tie stations for incoming supply, board-side 5 V, VM distribution and axle breakout.
inlet_station=(29,165)
for y,z in [inlet_station,(25.5,108),vm_station,(22,49),(-34,48)]:
 for yy in (y-3.4,y+3.4):cuts.append(b(-23,yy-.8,z-2,5,1.6,4))
# Incorporate the flat-floor crown and Rev E pack envelope using the existing holder study.
for i in range(2,10):add('CrownBolts',*orig['Crown'][i])
for key,g,c in [('CrownStudy','Crown',cyan),('Hatch','Hatch',dark),('PackLimit','PackLimit','455467'),('LeftBand','PackBands',gold),('RightBand','PackBands',gold),('PCMReserve','PCMReserve','bd8caa')]:
 add(g,shift(bat.getObject(key).Shape,z=46),c)
# Keep the optional protection envelope behind the full cable passage.
data["PCMReserve"]=[(shift(t,x=-3),c) for t,c in data["PCMReserve"]]
for g in ('CrownBolts','Crown','Hatch','PackLimit','PackBands','PCMReserve'):
 data[g]=[(shift(t,z=-rev.DROP),c) for t,c in data[g]]
# Rear ribs already support the pack. Leave the relief behind each strap open.
print('construct Frame',flush=True)
back=bucket.centered_joint(spine.fuse(boss).cut(C(cuts)).removeSplitter())
panel=door.removeSplitter()
add('Spine',back,'284861');add('Door',panel,cyan)
for g in ('Spine','Door','RadioBridge','BuckBridge'):
 a=compound(g)
 print(g,a.isValid(),len(a.Solids),flush=True)

# Replace the construction references with the saved designs for checks and views.
# The individual bodies use installed coordinates, while data uses the old axle offset.
from part_library import JOBS, load_bodies
bodies=load_bodies(Path('../parts'))
for _,name,group,index,_,_ in JOBS:
 data[group][index]=(shift(bodies[name].Shape,x=bucket.AXLE_X),data[group][index][1])
back=data['Spine'][0][0]
panel=data['Door'][0][0]
clip=data['RadioBridge'][0][0]
arch=data['BuckBridge'][0][0]
