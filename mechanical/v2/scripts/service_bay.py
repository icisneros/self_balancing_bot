"""Carrier-free service bay. Rebuild with FreeCAD Python. Dimensions in mm."""
import FreeCAD as A, Part
from frdm_stack import V, box, out
from pathlib import Path
from itertools import combinations
import math,sys,json

ref=A.openDocument(str(out/'NoCarrier.FCStd'))
base=A.openDocument(str(out.parent/'assembly/B2_Service.FCStd'))
dst=out/'ServiceBay'
dst.mkdir(exist_ok=True)
parts={}
colors={}
groups={}
routes={}
orange='f39a28'
teal='24a699'
red='db5340'
black='394661'
blue='2783bd'
violet='9267b5'
gold='e9b448'
X,Y,Z=V(1,0,0),V(0,1,0),V(0,0,1)


def cyl(p,r,h,axis=X):
    return Part.makeCylinder(r,h,V(*p),axis)


def union(*seq):
    return seq[0].multiFuse(list(seq[1:])).removeSplitter()


def add(key,s,c,g):
    parts[key]=s
    colors[key]=c
    groups[key]=g


def shift(s,dx):
    t=s.copy()
    t.translate(V(dx,0,0))
    return t


for obj in ref.Objects:
    k=obj.Name
    if k in ('Face','Back','WireExits','LeadSpace','FlashSweep'):continue
    s=obj.Shape
    if k in ('Posts','ScrewHeads'):
        s=Part.makeCompound([b for b in s.Solids if b.BoundBox.ZMin>60])
    if k=='CapReserve':s=shift(s,-1.5)
    add(k,s,obj.Tint,'Rear' if k in ('BackPosts','K64F','AGM01','Adapters','Radio','Switch') else 'Lid')

# Fill the obsolete third seat. Single printed hook captures a bare 3 mm
# strip between the servo and digital headers. The heel supports the board.
face=ref.Face.Shape.fuse(cyl((23,-21.05,53.87),3.12,3)).removeSplitter()
hook=union(box(16,-22.5,48.6,8.6,3,2.38),
           box(16,-22.5,50.8,1.55,3,2.53),
           box(19.5,-22.5,50.8,5.1,3,5))
# Trim coincident cover material so the hook can be inspected in isolation.
add('Hook',hook.cut(face),orange,'Lid')
add('Face',face,'7899aa','Lid')

# Radio seats on the two original lands. Stops engage the edge of the PCB
# while the bridge bears only on its unpopulated margins.
rear=ref.Back.Shape.copy()
bridge=box(-11.6,30,82,2.2,24,5)
for y,lip in [(30,33.65),(50.35,48.9)]:
    bridge=bridge.fuse(box(-19,y,81,9,3.65,7))
    bridge=bridge.fuse(box(-14.1,lip-.2,82,4,1.65,5))
    mid=y+1.825
    bridge=bridge.cut(cyl((-19.2,mid,84.5),1.05,5))
    rear=rear.cut(cyl((-23,mid,84.5),1.4,5))
    for z in (67.8,108.35):
        rear=rear.fuse(box(-19,mid+1.6 if y<40 else mid-3.6,z,4.5,2,1.85))
add('RadioKeeper',bridge.removeSplitter(),orange,'Rear')
add('RadioPlug',box(-15.5,36.9,54,4.4,10.2,9.8),'3d444f','Rear')

# Pololu board on insulated rear lands, two through-wall strap slots.
# Leave the component side facing the open bay.
for y in (-41,-28):
    rear=rear.fuse(box(-19,y,53,2.5,3,11))
for z in (49,65):
    rear=rear.cut(box(-23,-35, z,6,4,1.8))
add('Regulator',box(-16.5,-41.5,53,3,17,11),'247b54','Rear')
strap=box(-23,-34.5,49.4,10.2,3,17).cut(box(-22,-35,50.4,8.5,4,15))
add('RegBand',strap,'93a9a3','Rear')
# F1 insulated splice runs along Y in two saddles above the controller.
for y in (20,35):
    block=box(-19,y,130,23,3,8)
    block=block.cut(cyl((2,y-.5,134),2.65,4,Y))
    block=block.cut(box(2,y-.5,131.95,4,4,4.1))
    rear=rear.fuse(block)
add('Fuse',cyl((2,25.45,134),1.4,7.11,Y),gold,'Rear')
add('Sleeve',cyl((2,18,134),2.4,22,Y).cut(cyl((2,25.45,134),1.4,7.11,Y)),'c56741','Rear')
add('Back',rear.removeSplitter(),'4b7282','Rear')

# Cable routes represent clearance volumes. Use a round envelope per bundle.
def pipe(points,r):
    pts=[V(*p) for p in points]
    pieces=[]
    for a,b in zip(pts,pts[1:]):
        pieces.append(Part.makeCylinder(r,(b-a).Length,a,b-a))
    return Part.makeCompound(pieces+[Part.makeSphere(r,v) for v in pts[1:-1]])


def wire(key,points,r,c,g='RearWire'):
    add(key,pipe(points,r),c,g)
    routes[key]=dict(points=points,radius=r,polyline_mm=round(sum(math.dist(a,b) for a,b in zip(points,points[1:])),2))


def loop(side,dx):
    # Fixed and moving legs are parallel. Radius grows by half the stroke.
    r=9.5+dx/2
    leg=28.5-math.pi*dx/4
    y=side*(7+leg)
    p=V(-9.5,y,45)
    q=V(9.5+dx,y,45)
    edge=Part.Arc(p,V(dx/2,y+side*r,45),q).toShape()
    center=Part.Wire([Part.makeLine(V(-9.5,7*side,45),p),edge,Part.makeLine(q,V(9.5+dx,7*side,45))])
    circle=Part.Wire([Part.makeCircle(3,V(-9.5,7*side,45),Y)])
    return center.makePipeShell([circle],True,False),center.Length

for side,key,c in [(-1,'Drive',orange),(1,'Control',teal)]:
    # Drive = VM and M1/M2 on a six-way break. Control = four logic leads.
    s,l=loop(side,0)
    add(key+'Loop',s,c,'Flex')
    add(key+'Plug',box(-.5,-29 if side<0 else 6,50,9,23,11),c,'Lid')
    wire(key+'Tail',[(9.5,7*side,45),(9.5,3.2*side,45),(4,3*side,50),(4,3*side,55),(4,6*side,55)],2.6,c,'LidWire')
    add(key+'Anchor',box(-19,-7 if side<0 else 1,40,15,6,10),'697b89','Rear')
wire('MotorFeed',[(-5,-4,34),(-8,-4,37),(-8,-4,40)],2.45,orange)
# Adafruit J1 carries both motor pairs. J2 remains unused.
wire('MotorOne',[(6,-29,53),(6,-33,53),(9,-38,54),(14,-42,61),(14,-42,76.5),(14,-36.08,76.5)],1.55,orange,'LidWire')
wire('MotorTwo',[(2,-29,53),(2,-33,53),(3,-39,52),(9,-44,54),(10,-42,64),(10,-42,87),(10,-36.08,87)],1.55,orange,'LidWire')
wire('ShieldVM',[(4,-29,58),(4,-36,58),(7,-46,70),(7,-46,109),
                 (9,-36,117),(13,-25,118),(16.6,-16,116),(16.6,-16,107),(15.7,-16,106.5),(15.7,-16,104.333)],1.8,red,'LidWire')
wire('ShieldBus',[(4,29,58),(4,34,58),(10,34,65),(11,26,65),
                  (11,17,62),(11,13,56),(11,-16,56),(13.9,-16,56)],1.1,teal,'LidWire')
wire('ShieldLogic',[(11,13,56),(11,17,65),(11,19,73),(12,19,91),
                    (12,11,96),(12,6,98),(13.9,6,98)],1.05,teal,'LidWire')

# Fixed supply. The XT60 is upstream in the hatch. Keep F1 near the feedthrough.
wire('BatteryPos',[(9,23,146),(9,23,141),(5,16,140),(2,14,136),(2,14,134),(2,18,134)],1.15,red)
wire('Fused',[(2,40,134),(2,45,134),(3,46,126),(4,39,114),(-.5,38,99),(-.5,43.0968,99)],1.15,red)
wire('Switched',[(-.5,43.0968,93),(-.5,38,93),(-2,34,82),(-4,31,68),(-6.8,23,62),(-7,18,62),(-7,14,62)],1.25,red)
wire('BatteryNeg',[(10,30,146),(10,30,134),(7,30,119),(4,28,99),(3,24,79),
                   (-4.5,19,58.7),(-4.5,14,58.7)],1.15,black)
add('Split',box(-9,6,57,6,8,7),'8f6154','Rear')
wire('DriveFeed',[(-6,6,59),(-6,1,59),(-7,-4,54),(-7,-4,50)],1.8,red)
wire('RegIn',[(-9,10,62),(-12,10,62),(-15,-16,60),(-15,-24.5,60)],1.55,red)
wire('SolderPair',[(-15,-41.5,61),(-15,-48,61),(-17, -49,69),(-17.4,-47,83),(-17.4,-44,87)],1.15,blue)
wire('Peripherals',[(-15,-41.5,55),(-15,-46,55),(-15,-47,46),(-15,-26,46),(-15,-9,54),(-14,22,52),(-13,38.5,51),(-13,38.5,54)],1.25,blue)
wire('UART',[(-13,44,54),(-13,44,50),(-6,42,52),(0,35,53),(1,32,65),(2,20,70),(4,20,112),(10,20,122),(10,20,130),
             (8,18,137),(12,11,138),(13.3148,11,138)],.75,teal)
wire('BusFixed',[(-10.5,5,50),(-10.5,5,55),(-4,22,53),(-8,30,60),(-8,31,72),
                  (-8,31,128),(6,28,130),(7,21,132),(7,15,135),(3,-26,138),(6,-34,137),(13.3148,-34,137)],1,teal)
wire('LogicFixed',[(-5.5,3,50),(-5.5,3,53),(-2,0,56),(2,1,62),(3,-13,63),
                  (8,-14,65),(13.3148,-14,65)],1,teal)
wire('EncoderOne',[(4,6,34),(1,7,42),(-1.74,11,50),(-1.74,12,63),(1,16,72),(1,16,115),(1,14,129),
                    (2,10,131),(5,-7,130),(9,-7,133),(13.3148,-7,133)],1.15,violet)
wire('EncoderTwo',[(4,-6,34),(-1,-9,42),(-3,-12,49),(-3,-12,56),(-3,-10,66),(3,-3,69),(8,-2,65),(13.3148,-2,65)],1.15,violet)
# Branch to the common motor/encoder entry. The two encoder VCC/GND sets
# separate below the existing collector and stay with the drivetrain.
wire('EncoderPower',[(-15,-26,46),(-14,-23,40),(-12,-16,36),(-8,-12,34)],1.15,blue)
