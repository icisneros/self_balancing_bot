"""B2 Rev 13. Construct the installed assembly from hardware and dimensional features."""
import FreeCAD as A
import Part
from pathlib import Path
import math, os, sys, json, zipfile

root = Path(__file__).resolve().parents[1]
folder = root/'assembly'
library = root.parent/'common/components'
V = A.Vector

def hardware():
    """Restore local BREP models to their reference datums before applying B2 offsets."""
    centers = json.loads((library/'hardware.json').read_text())
    parts = {}
    with zipfile.ZipFile(library/'hardware.zip') as z:
        for name, center in centers.items():
            shape = Part.Shape()
            shape.importBrepFromString(z.read(name+'.brep').decode())
            shape.translate(V(*center))
            parts[name] = shape
    return parts

def features(d):
    groups={}
    def add(n,s,c,g,t=0):
        if g not in groups:groups[g]=d.addObject('App::DocumentObjectGroup',g)
        o=d.addObject('Part::Feature',n)
        o.Shape=s
        o.addProperty('App::PropertyString','Tint').Tint=c
        o.addProperty('App::PropertyString','Module').Module=g
        o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(c))
        o.ViewObject.DisplayMode='Shaded'
        o.ViewObject.Transparency=t
        groups[g].addObject(o)
    return add

box=lambda x,y,z,a,b,c: Part.makeBox(a,b,c,V(x,y,z))
def profile(x,depth,points,r=0,edge=0):
    pts=[V(x,y,z) for y,z in points]
    s=Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(depth,0,0))
    if r:
        s=s.makeFillet(r,[e for e in s.Edges if e.BoundBox.XLength>depth-.01])
    if edge:
        s=s.makeFillet(edge,[e for e in s.Edges if e.BoundBox.XLength<.001])
    return s
X=V(1,0,0)
def disc(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z),X)
def hexagon(x,y,z,af,h):
    return profile(x,h,[(y+af/math.sqrt(3)*math.cos(i*math.pi/3),
                         z+af/math.sqrt(3)*math.sin(i*math.pi/3)) for i in range(6)])
Y=61.5
def rounded(x,y,z,l,w,h,r):
    b=box(x,y,z,l,w,h)
    return b.makeFillet(r,[e for e in b.Edges if e.BoundBox.ZLength>h-.01])
def pocket(s,x,y,z):
    # Front driver well, through-hole, rear socket and open lateral nut channel.
    rear=disc(-30,y,z,5.5,x+26).fuse(box(-30,y if y>0 else y-18,z-5.5,x+26,18,11))
    return s.cut(rear).cut(disc(x+4,y,z,4.8,35-x)).cut(disc(x-4.1,y,z,1.8,8.2))

def chassis(parts):
    # Machine the housings before lowering the upper body onto the axle module.
    d=A.newDocument('Chassis')
    add=features(d)
    gold='f2b648'
    top=142
    def cyl(r,l,p,axis):
        return Part.makeCylinder(r,l,V(*p),V(*axis))
    for side in ['Left','Right']:
        for n,c in zip(['Wheel','Motor','Hub'],['26313c','95a7b3',gold]):
            add(side+n,parts[side+n],c,'RunningGear')
    # Open-top motor tub and removable end plates.
    base=rounded(-24,-65,-16,48,130,58,4).cut(box(-21,-62.5,-13.5,42,125,59))
    base=base.cut(cyl(13.3,140,(0,-70,0),(0,1,0)))
    switch=parts['PowerSwitch']
    base=base.cut(box(17,25,18.5,12,14,21))
    for sign in (-1,1):
        plate=box(-22,65 if sign>0 else -67.5,-15,44,2.5,37)
        plate=plate.cut(cyl(5,140,(0,-70,0),(0,1,0)))
        for z in (-8.5,8.5):
            plate=plate.cut(cyl(1.8,140,(0,-70,z),(0,1,0)))
        for x in (-16,16):
            hole=cyl(1.8,140,(x,-70,16),(0,1,0))
            base=base.cut(hole)
            plate=plate.cut(hole)
        add('EndPlate',plate,'233548','Plinth',62)
    add('InlinePlugs',box(-8,-31,36,12,62,10),'be8acc','Routing',45)
    add('Slack',box(-11,-44,47,20,88,9),'9063b2','Routing',48)
    add('RigidTray',box(-15,-52.5,top-82,3,105,82),gold,'Carrier')
    for n,c in zip(['Supports','RedBoard','MotorShield','IMU','Bluetooth'],
                   ['dfad56','bf4342','196899','1ba88e','25816b']):
        s=parts[n]
        s.translate(V(-12,-52.5,top-(5 if n=='Bluetooth' else 0)))
        add(n,s,c,'Carrier')
    for n,c in [('Battery','3388db'),('BatteryHarness',gold)]:
        s=parts[n]
        s.translate(V(0,0,22))
        add(n,s,c,'Cell')
    # Illustrative fixed-side routing corridors. Ends stop short of real terminations.
    for y,high,c in [(-51,84,'d7593f'),(-47,82,'32394c'),(24,116,'078684'),(28,112,'f79a3c'),(46,77,'6d68ae')]:
        pts=[V(11,y*.87,45),V(13,y*.87,57),V(15,y,67),V(16,y,high)]
        pieces=[]
        for a,b in zip(pts,pts[1:]):
            pieces.extend([Part.makeCylinder(1.15,(b-a).Length,a,b-a),Part.makeSphere(1.15,b)])
        s=pieces[0].multiFuse(pieces[1:])
        add('Route',s,c,'Routing')
    add("USBGripEnvelope",box(-9,-94,114,12,39,12),"738594","Routing",48)

    pad=[(-45,48),(45,48),(45,140),(-45,140)]
    add('RaisedField',profile(26,1.5,pad,15),'b4e3d5','Skin',65)
    base=base.fuse(box(21,24,18,3,16,22)).removeSplitter()
    for y in (-65,55):
        base=base.fuse(box(-18,y,39,29,10,3))
    switch.translate(V(0,62-56.25,114-93))
    add('Rocker',switch,'d54831','Structure')
    # Lower seam shoulders leave two 1 mm steps after the housing trim.
    for sign in (-1,1):
        y=57 if sign==1 else -75
        base=base.fuse(box(-10,y,36,4,18,18)).cut(disc(-16,sign*69,48,1.8,12))
        base=base.fuse(box(-3,sign*58.5-1.5,41.5,7 if sign==1 else 5,3,3.5))
    base=base.removeSplitter()
    base=base.common(box(-30,-65,-20,60,130,62))
    mid=rounded(-24,-68,42,50,136,104,8).cut(box(-21,-55,41,44,110,106))
    mid=mid.cut(box(-11,-75,112,16,22,16))
    mid=mid.cut(box(-9,62,102.5,18,10,23))
    mid=mid.cut(box(-6.5,53,104.3,13,12,19.4)).cut(box(-8,54,103,16,5.5,22))
    cap=box(-24,-68,146,50,136,58)
    cap=cap.makeFillet(22,[e for e in cap.Edges if e.BoundBox.XLength>49 and e.BoundBox.ZMin>203])
    cap=cap.makeFillet(8,[e for e in cap.Edges if e.BoundBox.XLength<.01 and e.BoundBox.ZMax>147])
    cap=cap.cut(box(-21,-50,149,42,100,39)).cut(box(5,-18,145,13,36,5))
    for sign in [-1,1]:
        y=sign*32
        cap=cap.cut(rounded(-14,y-7,191.5,28,14,15,4))
        bar=Part.makeCylinder(4.5,16,V(0,y-8,199),V(0,1,0))
        cap=cap.fuse(bar)
    def join(lo,hi,seam,z):
        for sign in [-1,1]:
            y=sign*Y
            # The lower tongue fits a channel open to the seam below.
            a=56 if sign==1 else -68
            hi=hi.cut(box(-10,55.7 if sign==1 else -69,seam-.1,4.3,13.3,z-seam+6.4))
            tongue=box(-10,a,seam-5,4,12,z-seam+11)
            lo=lo.fuse(tongue).cut(disc(-11,y,z,1.8,6))
            hi=pocket(hi,-10,y,z)
            # Short locating keys set back from tool paths
            length=7 if sign==1 else 5
            lo=lo.fuse(box(-3,sign*58.5-1.5,seam-.5,length,3,3.5))
            hi=hi.cut(box(-3.3,sign*58.5-1.8,seam-.1,length+.6,3.6,3.5))
        return lo.removeSplitter(),hi.removeSplitter()
    base,mid=join(base,mid,42,49)
    mid,cap=join(mid,cap,146,154)
    for sign in [-1,1]:
        for z in (65,135):mid=pocket(mid,12,sign*Y,z)
        cap=pocket(cap,12,sign*Y,171)
    face=box(12,-80,41,30,160,106)
    panel=mid.common(face)
    frame=mid.cut(face)
    for sign in [-1,1]:
        panel=panel.fuse(box(19,sign*36-1.5,52,4.2,3,84))
        panel=panel.fuse(box(9,sign*58.5-1.7,78,3.3,3.4,24))
        frame=frame.cut(box(8.6,sign*58.5-2,77.7,4,4,24.6))
    opening=box(12,-80,148,30,160,41)
    hatch=cap.common(opening)
    cap=cap.cut(opening)
    add('MotorTub',base,'233548','Plinth',64)
    add('Frame',frame.removeSplitter(),'1e3047','Structure',55)
    add('SeatedCover',panel.removeSplitter(),'83cbb9','Skin',64)
    add('CrownFrame',cap.removeSplitter(),'83cbb9','Crown',62)
    add('BatteryFace',hatch.removeSplitter(),'233548','Hatch',68)
    return d

DROP=4
REAR=2
def offset(shape,x=0,z=0):
    s=shape.copy()
    s.translate(V(x,0,z))
    return s

def trim_rear(s):
    # Parallel section between end of the R8 corner and rear clamp face.
    return offset(s.common(box(-50,-90,0,34,180,250)),REAR).fuse(
        s.common(box(-16+REAR,-90,0,70,180,250))).removeSplitter()


def electronics(src, parts):
    d=A.newDocument("electronics")
    add=features(d)
    # Move the upper shell and electronics down by DROP. The wheel axis stays fixed.
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Name in ('IMU','RigidTray','Supports','RaisedField'):continue
        s=o.Shape.copy()
        dz=-DROP
        if o.Name=='MotorTub':
            s=s.common(box(-40,-80,-20,80,160,45)).fuse(
                offset(s.common(box(-40,-80,25+DROP,80,160,50)),z=dz)).removeSplitter()
            dz=0
        elif o.Module=='Plinth' or o.Name.startswith(('Left','Right')):dz=0
        elif o.Name in ('Slack','InlinePlugs'):dz=-2
        elif o.Name in ('Frame','CrownFrame'):s=trim_rear(s)
        if o.Name=='Frame':
            # Recut the side switch port 1.5 forward to ease the IMU connector turn.
            s=s.fuse(box(-9,55,102.5,18,13,23)).removeSplitter()
            s=s.cut(box(-7.5,62,102.5,18,10,23))
            s=s.cut(box(-5,53,104.3,13,12,19.4)).cut(box(-6.5,54,103,16,5.5,22))
        if o.Name=='Rocker':s=offset(s,x=1.5)
        if o.Name=='SeatedCover':
            field=offset(src.RaisedField.Shape,x=-1.5)
            s=s.cut(field)
            add('FlushField',offset(field,z=dz),'b4e3d5','Skin',65)
        add(o.Name,offset(s,z=dz),o.Tint,o.Module,o.ViewObject.Transparency)
    tray=src.RigidTray.Shape.copy()
    ref=src.Supports.Shape.Solids
    imu=offset(src.IMU.Shape,x=4.3)
    pcb=imu.Solids[0]
    holes=sorted(set((round(f.Surface.Center.y,6),round(f.Surface.Center.z,6))
                   for f in pcb.Faces if isinstance(f.Surface,Part.Cylinder)
                   and abs(f.Surface.Radius-1.55575)<.001))
    assert len(holes)==2
    def component(n,s,c,g='Carrier'):
        add(n,offset(s,z=-DROP),c,g,40 if g=='Routing' else 0)
    component('IMU',imu,'1ba88e')
    posts=[(s.BoundBox.Center.y,s.BoundBox.Center.z) for s in ref[:4]]+holes
    for i,(y,z) in enumerate(posts):
        # Same donor post, 5 stud and 2 nut for all six positions.
        post,stud,nut=[ref[j].copy() for j in (0,4,5)]
        shift=V(0,y-post.BoundBox.Center.y,z-post.BoundBox.Center.z)
        for s in (post,stud,nut):s.translate(shift)
        if i>=4:
            nut.translate(V(pcb.BoundBox.XLength-1.6+1,0,0))
            washer=disc(pcb.BoundBox.XMax,y,z,2,1).cut(disc(-6,y,z,1.35,1.5))
            component('InsulatingRing',washer,'e7ebde')
        post=post.cut(disc(-12.1,y,z,1.25,3.1))
        tray=tray.cut(disc(-16,y,z,1.4,5))
        # Smooth thread proxy, M2.5 x 6 through the 3 tray.
        screw=disc(-15,y,z,1.25,6).fuse(disc(-17,y,z,2.25,2))
        name='Arduino' if i<4 else 'Sensor'
        for n,s,c in [('Post',post,'d3a545'),('Stud',stud,'c89639'),('Nut',nut,'c3cbd1'),('RearScrew',screw,'7c899c')]:
            component(name+n,s,c)
    component('RigidTray',tray,'f2b648')
    # Trial housings include the mating pins. Subtract their occupied volume.
    sock=box(-5.9,26.34,112.86,2.64,20.32,10)
    component('IMUPlug',sock.cut(imu),'38445b','Routing')
    component('TailSpace',box(-10,26.4,123.3,3,20.2,2.5),'df9571','Routing')
    top=box(8.6,-47.5,131.478,10,8,3.1)
    component('ShieldPlug',top.cut(src.MotorShield.Shape),'485868','Routing')
    component('ShieldTurn',box(15,-47.5,119,6,8,12.478),'d68054','Routing')
    # Match the V1 audit's encoder exits and collector, fixed in the axle frame.
    for n,coords in [('LeftExit',(-5,6,20.5,14,6,8)),('RightExit',(-9,-12,20.5,14,6,8)),
                     ('Collector',(-10,-17,28.5,20,34,5))]:
        add(n,box(*coords),'ae90be','Routing',45)
    return d

CAPTIVE=('UpperJoint','HatchClamps')
mounts=[(-35,61),(14,61),(-10,135.5)]

def fasten(src, parts):
    d=A.newDocument("fasten")
    add=features(d)
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Name in ('MotorTub','CrownFrame','Frame','RigidTray'):continue
        s=o.Shape.copy()
        if o.Name=="Bluetooth":s.translate(V(0,-5,0))
        if o.Name=="Bluetooth":add("RadioSocket",box(-10.2,24.88,60.46,2.8,15.24,10).cut(s),"506076","Routing",35)
        add(o.Name,s,o.Tint,o.Module,o.ViewObject.Transparency)
    def bolt(g,y,z,back,front,length,reverse=False):
        # M3 shank with trial 5.7 x 1.8 button head and 5.5 AF nut. The crown nuts
        # seat directly in hex pockets. Other joints keep two 7 OD washers.
        w=0 if g in CAPTIVE else .5
        for x in (back-.5,front) if w else ():
            add('Washer',disc(x,y,z,3.5,.5).cut(disc(x-.1,y,z,1.6,.8)),'94a8bc',g)
        h=back-w if reverse else front+w
        n=front+w if reverse else back-w-2.4
        shank=disc(h if reverse else h-length,y,z,1.5,length)
        head=disc(h-1.8 if reverse else h,y,z,2.85,1.8)
        head=head.cut(hexagon(h-2 if reverse else h+.6,y,z,2,1.4))
        add('KitBolt',shank.fuse(head),'ea9850' if length==16 else 'f5c866',g)
        add('KitNut',hexagon(n,y,z,5.5,2.4).cut(disc(n-.1,y,z,1.51,3)),'a0b2bd',g)
    base=src.MotorTub.Shape.copy()
    mid=src.Frame.Shape.copy()
    cap=src.CrownFrame.Shape.copy()
    def seam(lo,hi,z,g):
        for sign in [-1,1]:
            y=sign*Y
            # 5.5 each side of X=-10. Keep the old bearing plane and hole centers.
            h=38 if g=='LowerJoint' else 142
            hi=hi.cut(box(-10,55.7 if sign>0 else -69,h-.1,5.8,13.3,z-h+6.4))
            rear=disc(-15.5,y,z,5.5,1.6).fuse(box(-15.5,y if sign>0 else -68,z-5.5,1.6,6.5,11))
            hi=hi.fuse(rear).cut(disc(-16,y,z,1.8,7))
            lo=lo.fuse(box(-10,56 if sign>0 else -68,h-5,5.5,12,z-h+11))
            lo=lo.cut(disc(-11,y,z,1.8,8))
            bolt(g,y,z,-15.5,-4.5,16)
        return lo.removeSplitter(),hi.removeSplitter()
    base,mid=seam(base,mid,45,'LowerJoint')
    mid,cap=seam(mid,cap,150,'UpperJoint')
    for sign in (-1,1):
        for z in [61,131,167]:
            bolt('HatchClamps' if z==167 else 'Clamps',sign*Y,z,8,16,12)
    # The rear panel carries the tray independently of both covers.
    tray=src.RigidTray.Shape.fuse(box(-15,-16,137,3,12,3.5))
    tray=tray.cut(box(-16,41.5,97,5,13,25))
    for y,z in mounts:
        mid=mid.fuse(disc(-19,y,z,4.75,4)).cut(disc(-23,y,z,1.8,9))
        tray=tray.cut(disc(-16,y,z,1.8,5))
        bolt('TrayClamps',y,z,-22,-12,16,True)
    for y,z in [(-44,92),(44,86)]:
        mid=mid.fuse(disc(-19,y,z,2,6.3))
        hole=disc(-16,y,z,2.25,5)
        if y>0:
            hole=hole.fuse(box(-16,y-1,z-2.25,5,2,4.5))
            for dy in [-1,1]:hole=hole.fuse(disc(-16,y+dy,z,2.25,5))
        tray=tray.cut(hole)
    add('MotorTub',base,'233548','Plinth',64)
    add('Frame',mid.removeSplitter(),'1e3047','Structure',55)
    add('RigidTray',tray.removeSplitter(),'f2b648','Carrier')
    add('CrownFrame',cap.removeSplitter(),'83cbb9','Crown',62)
    return d

RAIL=147    # Top of the crown front rail
SEAT=147.5  # Underside of the pack
GAP=.3      # Clearance above and below each front cover
STRAPS=(-30,30)
STATIONS=(-30,-10,10,30)

def cable_port():
    # Full clear width of the bay, with radiused ends inside the side walls.
    return rounded(5,-53,141,13,106,7,2.5)

def nut_pocket(s,seat,y,z):
    """Side-loading M3 nut slot behind a clamp face. A rear wall keeps the nut in."""
    side=box(seat-4.6,56 if y>0 else -68,z-5.5,4.6,12,11)
    s=s.fuse(side.common(rounded(-22,-68,140,48,136,60,8)))
    slot=hexagon(seat-2.6,y,z,5.8,2.6).fuse(box(seat-2.6,y if y>0 else y-9,z-2.9,2.6,9,5.8))
    return s.cut(slot).cut(disc(seat-5,y,z,1.8,6))

def battery(src, parts):
    d=A.newDocument("battery")
    add=features(d)
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Module in ('Crown','Hatch'):continue
        s=o.Shape.copy()
        # The pack sits on the floor ribs and against the strap bridge.
        if o.Name=='Battery':s=offset(s,x=-2,z=-2)
        if o.Name=='BatteryHarness':s=offset(s,z=-2)
        add(o.Name,s,o.Tint,o.Module,o.ViewObject.Transparency)
    # Preserve the external shoulders, fastener seats, joint interfaces and fastener access.
    shell=src.CrownFrame.Shape.fuse(src.BatteryFace.Shape).removeSplitter()
    for y in (-32,32):
        shell=shell.cut(box(-5,y-7,190,10,14,11))
        shell=shell.fuse(box(-14,y-7,187,28,14,2))
        shell=shell.fuse(Part.makeCylinder(3.75,16,V(0,y-8,195.75),V(0,1,0)))
    shell=shell.cut(box(-19,-53,145,42,106,41))
    # A higher center recess leaves 3 mm at the sides of both threading wells.
    shell=shell.cut(rounded(-14,-22,185,32,44,11,4))
    # Four threading stations. The outer pair holds the pack near both ends.
    bridge=box(-19,-39,153,4.5,78,22)
    for y in STATIONS:
        bridge=bridge.cut(box(-20,y-7,152,3,14,24))
    shell=shell.fuse(bridge)
    # Floor ribs lift the pack so a strap passes below it at any station.
    for y,w in ((-38,3),(-20,4),(0,4),(20,4),(38,3)):
        shell=shell.fuse(box(-19,y-w/2,144,24,w,SEAT-144))
    # Front rail, 5 high. It also carries the lower edge of the hatch opening.
    shell=shell.fuse(box(18,-54,144,6,108,RAIL-144)).removeSplitter()
    for seat,z in ((-15.5,150),(8,167)):
        for y in (-Y,Y):shell=nut_pocket(shell,seat,y,z)
    # One common cut before the hatch split keeps the two edges aligned.
    shell=shell.cut(cable_port()).removeSplitter()
    face=box(12,-80,RAIL,30,160,187-RAIL)
    cap=shell.cut(face).removeSplitter()
    door=shell.common(box(12,-80,RAIL+GAP,30,160,187-RAIL-2*GAP)).removeSplitter()
    add('CrownFrame',cap,'83cbb9','Crown',62)
    add('BatteryFace',door,'233548','Hatch',68)
    # XZ section of a low-profile one-wrap strap. Ends are represented by an overlap.
    def belt(x0,x1,z0,z1,r,y):
        s=box(x0,y-6,z0,x1-x0,12,z1-z0)
        return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.YLength>11.9])
    for y in STRAPS:
        band=belt(-18.5,6.5,SEAT-1,SEAT+34,1,y).cut(box(-17.5,y-6,SEAT,23,12,33))
        add('Tie',band,'ee843d','Strap')
        add('Overlap',box(6.5,y-6,SEAT+3,1,12,26),'f6bd4c','Strap')
    return d

station=24
width=10
radius=12.5     # 0.3 around the motor can, shared by saddle and retainer
screw_x=17
def rod(r,y,w):
    return Part.makeCylinder(r,w,V(0,y,0),V(0,1,0))
def post(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z))
def hex_z(x,y,z,af,h):
    # Flats face +X and -X, corners point along Y.
    pts=[V(x+af/math.sqrt(3)*math.sin(i*math.pi/3),y+af/math.sqrt(3)*math.cos(i*math.pi/3),z) for i in range(6)]
    return Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(0,0,h))
def saddle(sign):
    """Lower half seat joined to both tub walls, with nut slots open toward the center."""
    y=station*sign
    web=box(-21.5,y-width/2,-13.7,43,width,13.7).cut(rod(radius,y-width/2,width))
    for x in (-screw_x,screw_x):
        web=web.cut(post(x,y,-10,1.8,11)).cut(hex_z(x,y,-7.8,5.8,2.8))
        web=web.cut(box(x-2.9,y-6 if sign>0 else y,-7.8,5.8,6,2.8))
    slot=box(-6 if sign>0 else -10,62 if sign>0 else -66,6,16,4,15.5)
    slot=slot.makeFillet(1.5,[e for e in slot.Edges if e.BoundBox.YLength>3])
    return web,slot
def retainer():
    """One cap for both motors. Four recessed M3 x 12 screws enter from above."""
    s=None
    for sign in (-1,1):
        y=station*sign-width/2
        arch=rod(15.7,y,width).common(box(-16,y,0,32,width,16))
        for x in (-20.6,13.2):arch=arch.fuse(box(x,y,0,7.4,width,6))
        s=arch if s is None else s.fuse(arch)
    for x in (-20.6,15.6):s=s.fuse(box(x,-station,0,5,2*station,4))
    for sign in (-1,1):
        s=s.cut(rod(radius,station*sign-width/2,width))
        for x in (-screw_x,screw_x):
            s=s.cut(post(x,station*sign,-1,1.8,8)).cut(post(x,station*sign,3.8,3.2,14))
            s=s.cut(box(x if x>0 else x-5,station*sign-3.2,3.8,5,6.4,14))
    return s.removeSplitter()
def gusset(tub,frame):
    """Brace each lower tongue fore and aft, inside the frame side walls."""
    for sign in (-1,1):
        def slab(x,l,a,b,z,h):
            return box(x,a if sign>0 else -b,z,l,b-a,h)
        pts=[V(x,50.7*sign,z) for x,z in [(-17.5,35),(8,35),(8,40),(-4.5,51),(-10,51),(-17.5,41)]]
        rib=Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(0,4*sign,0))
        # 45 degree haunch carries the rib into the end wall and prints without support.
        pts=[V(-17.5,y*sign,z) for y,z in [(50.7,35),(62.6,35),(62.6,23.1)]]
        haunch=Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(25.5,0,0))
        tub=tub.fuse(haunch).fuse(slab(-17.5,25.5,50.7,55.2,34.5,3.5)).fuse(rib)
        tub=tub.fuse(slab(-10,5.5,54.5,56.2,35,16))
        frame=frame.cut(slab(-10,5.8,54.9,55.8,37.9,13.5))
    return tub.removeSplitter(),frame.removeSplitter()
def relief(x,y,z,a,b,c,axis=0,r=3):
    s=box(x,y,z,a,b,c)
    return s.makeFillet(r,[e for e in s.Edges if
                           (e.BoundBox.XLength,e.BoundBox.YLength)[axis]>.01])
def cover(doc):
    s=doc.SeatedCover.Shape.fuse(doc.FlushField.Shape).removeSplitter()
    for y in (-32,2):
        for z in (50,70,94,114):
            s=s.cut(relief(22,y,z,1.9,30,16))
    for z in (66,110):
        s=s.fuse(box(19,-36,z,4,72,3))
    s=s.fuse(box(20,-36,88,3,72,3))
    s=s.fuse(box(20,-1.5,46,3,3,88))
    for side in (-1,1):
        s=s.cut(relief(16,54 if side>0 else -62,74,5,8,46,1,2))
    s=s.removeSplitter().cut(doc.FlushField.Shape)
    return s.common(box(0,-80,38+GAP,40,160,104-2*GAP)).removeSplitter()

def motor_support(src, parts):
    d=A.newDocument("motor_support")
    add=features(d)
    tub=src.MotorTub.Shape.copy()
    for sign in (1,-1):
        web,slot=saddle(sign)
        tub=tub.cut(slot).fuse(web).removeSplitter()
    tub,frame=gusset(tub,src.Frame.Shape)
    cap=retainer()
    for s in (tub,frame,cap):
        assert s.isValid() and len(s.Solids)==1
    mods=dict(MotorTub=tub,Frame=frame,SeatedCover=cover(src))
    for o in src.Objects:
        if not hasattr(o,'Tint'):continue
        add(o.Name,mods.get(o.Name,o.Shape.copy()),o.Tint,o.Module,o.ViewObject.Transparency)
    add('MotorRetainer',cap,'3ca397','DriveRetainer',0)
    for y in (-station,station):
        for x in (-screw_x,screw_x):
            bolt=post(x,y,-8.2,1.5,12).fuse(post(x,y,3.8,2.85,1.8)).cut(hex_z(x,y,4.4,2,1.4))
            add('RetainerBolt',bolt,'f5c866','DriveRetainer',0)
            add('RetainerNut',hex_z(x,y,-7.4,5.5,2.4).cut(post(x,y,-7.5,1.51,3)),'a0b2bd','DriveRetainer',0)
    return d


def wheel_hardware(add):
    """Two 4-40 x 3/8 pan heads per wheel and one 4-40 x 3/16 hub set screw.

    Lengths are nominal estimates. The thread inside the hub is drawn at the tap size.
    """
    for side,sign in (('Left',1),('Right',-1)):
        for i in (1,-1):
            x,z=4.49*i*sign,4.49*i
            def rod_at(r,start,length):
                return Part.makeCylinder(r,length,V(x,sign*start,z),V(0,sign,0))
            s=rod_at(1.13,72.575,4.925).fuse(rod_at(1.42,77.5,4.6)).fuse(rod_at(2.78,82.1,2))
            for a,b in ((2.6,.7),(.7,2.6)):
                s=s.cut(box(x-a/2,83.1*sign if sign>0 else -84.2,z-b/2,a,1.1,b))
            add(side+'WheelScrew',s.removeSplitter(),'c3cbd1','RunningGear')
        add(side+'SetScrew',post(0,75*sign,1.5,1.25,4.76),'4b5560','RunningGear')

def drive_hardware(src, parts):
    d=A.newDocument("drive_hardware")
    add=features(d)
    for o in src.Objects:
        if hasattr(o,'Tint'):
            add(o.Name,o.Shape.copy(),o.Tint,o.Module,o.ViewObject.Transparency)
    for name,s in parts.items():
        if not name.startswith(('LeftMotor','RightMotor','LeftPlate','RightPlate')) or name.endswith('Motor'):
            continue
        if 'Plate' in name:
            s.translate(V(5.4 if 'Front' in name else -5.4,0,3.8))
        add(name,s,'e4a95c' if 'Nut' not in name else '8e9aa6','DriveHardware',0)
    wheel_hardware(add)
    return d

cx,cz=-.5,99
bolts=[(cx,cz+i) for i in (-17,17)]
anchors=[(20.5,68.5),(44.5,68.5)]
def moved(s,x=0,y=0,z=0):
    a=s.copy()
    a.translate(V(x,y,z))
    return a
def round_y(x,y,z,w,h,l,r):
    a=box(x,y,z,w,h,l)
    return a.makeFillet(r,[e for e in a.Edges if e.BoundBox.YLength>h-.001])
def bore(x,y,z,r,l,side=False):
    return Part.makeCylinder(r,l,V(x,y,z),V(0,1,0) if side else V(1,0,0))
def switch_bay(old):
    # Restore the former cut only, above the panel key. Seat the 2.9812 bezel.
    frame=old.fuse(box(-8,55,98.5,19,13,23)).removeSplitter()
    frame=frame.cut(box(cx-6.6,54,cz-9.9,13.2,10,19.8))
    frame=frame.cut(box(cx-8,62.0188,cz-11,16,8,22))
    frame=frame.cut(round_y(cx-9.2,65,cz-21.8,18.4,6,43.6,3.4))
    keeper=round_y(cx-8.8,65,cz-21.4,17.6,2,42.8,3)
    keeper=keeper.cut(box(cx-5.4,64,cz-8.1,10.8,4,16.2))
    # Open the front of the aperture for the fingertip.
    edges=[e for e in keeper.Edges if e.BoundBox.YMin>66.99 and abs(e.CenterOfMass.z-cz)<9 and abs(e.CenterOfMass.x-cx)<6]
    keeper=keeper.makeChamfer(1.3,edges)
    for x,z in bolts:
        drill=bore(x,54,z,1.8,15,True)
        frame=frame.cut(drill)
        keeper=keeper.cut(drill)
    return frame.removeSplitter(),keeper
def cradle(old):
    # Keep the locating slot intact and open the existing terminal relief downwards.
    tray=old.cut(box(-16,41.5,90.5,5,12,15)).cut(box(-16,50,74,5,5,22))
    # Rear support lands and a toe behind the connector. Face plane X=-11.5.
    for y in (25,37):
        tray=tray.fuse(box(-12,y,70,.5,3,30))
    tray=tray.fuse(box(-12,26,67.6,1.35,13,2.4))
    # Bridge over the populated region. Lips bear on outer PCB margins.
    clip=box(-8.4,21.5,82,1.6,22,7)
    for y in [21.5,40.8]:
        clip=clip.fuse(box(-12,y,69,5.2,2.7,13))
        clip=clip.fuse(box(-10,y,82,3.2,2.7,7))
        clip=clip.fuse(box(-9.9,24.2 if y<30 else 39.4,73.4,3.1,1.4,15.6))
    for y,z in anchors:
        clip=clip.fuse(bore(-12,y,z,4.1,5.2))
        drill=bore(-16,y,z,1.8,12)
        tray=tray.cut(drill)
        clip=clip.cut(drill)
    return tray.removeSplitter(),clip.removeSplitter()
def route(points):
    pts=[V(*v) for v in points]
    bits=[]
    for a,b in zip(pts,pts[1:]):
        bits.extend([Part.makeCylinder(1.65,(b-a).Length,a,b-a),Part.makeSphere(1.65,b)])
    return bits[0].fuse(bits[1:]).removeSplitter()
def kit(add,side):
    # Local X points from screw head toward nut. Copy the kit head envelope.
    length,span,g=(16,12,'Structure') if side else (12,8.2,'Carrier')
    def ring(x):return bore(x,0,0,3.5,.5).cut(bore(x-.1,0,0,1.6,.7))
    bolt=bore(-.5,0,0,1.5,length).fuse(bore(-2.3,0,0,2.85,1.8)).cut(hexagon(-2.4,0,0,2,1.4))
    nut=hexagon(span+.5,0,0,5.5,2.4).cut(bore(span+.4,0,0,1.51,2.6))
    for u,z in bolts if side else anchors:
        for name,s,c in [('Bolt',bolt,'eca551'),('Nut',nut,'a0b2bd'),('Washer',ring(-.5),'8194a5'),('Washer',ring(span),'8194a5')]:
            a=s.copy()
            if side:a.rotate(V(),V(0,0,1),-90)
            a.translate(V(u,67,z) if side else V(-15,u,z))
            add(('Bezel' if side else 'Radio')+name,a,c,g,0)


def service(src, parts):
    d=A.newDocument("B2Service")
    add=features(d)
    frame,keeper=switch_bay(src.Frame.Shape)
    tray,clip=cradle(src.RigidTray.Shape)
    for a in (frame,keeper,tray,clip):
        assert a.isValid() and len(a.Solids)==1
    mods=dict(Frame=frame,RigidTray=tray,Rocker=moved(src.Rocker.Shape,cx-1.5,.0188,cz-110),
              FromPack=route([(11,10,147),(11,10,137),(10,36,136),(2,39,126),(2,37,cz+5),(cx,41,cz)]),
              ToStack=route([(cx,41,cz-6),(cx,34,cz-6),(3,24,86),(4,24,71),(6,15,68)]))
    for o in src.Objects:
        if hasattr(o,'Tint'):add(o.Name,mods.get(o.Name,o.Shape.copy()),o.Tint,o.Module,o.ViewObject.Transparency)
    add('FromPack',mods['FromPack'],'e15d30','Routing',25)
    add('ToStack',mods['ToStack'],'e8942a','Routing',25)
    add('BezelKeeper',keeper,'508e96','Structure',0)
    add('RadioBridge',clip,'3ca397','Carrier',0)
    kit(add,True)
    kit(add,False)
    return d


def rebuild(target):
    import FreeCADGui as G
    G.showMainWindow()
    parts=hardware()
    doc=chassis(parts)
    for operation in (electronics, fasten, battery, motor_support, drive_hardware, service):
        print(operation.__name__,flush=True)
        doc.recompute()
        previous=doc
        doc=operation(previous,parts)
        A.closeDocument(previous.Name)
    doc.recompute()
    count=sum(hasattr(o,'Tint') for o in doc.Objects)
    assert count==175,count
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    target.parent.mkdir(parents=True,exist_ok=True)
    doc.saveAs(str(target))
    A.closeDocument(doc.Name)

if __name__=='__main__':
    rebuild(folder/'B2_Service.FCStd')
    if os.getenv('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
