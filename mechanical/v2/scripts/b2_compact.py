"""Review 06. Move the rear skin, leave the pin-side datum fixed."""
from b2_recess import A,Part,V,disc,box,out
import os,sys
DROP=4
REAR=2
def moved(shape,x=0,z=0):
    s=shape.copy()
    s.translate(V(x,0,z))
    return s

def trim_rear(s):
    # Parallel section between end of the R8 corner and rear clamp face.
    return moved(s.common(box(-50,-90,0,34,180,250)),REAR).fuse(
        s.common(box(-16+REAR,-90,0,70,180,250))).removeSplitter()

def main():
    import FreeCADGui as G
    G.showMainWindow()
    src=A.openDocument(str(out/'review5/B2_Recessed.FCStd'))
    d=A.newDocument('CompactB2')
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
    # Work in the previous tray coordinates until final Z translation.
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Name in ('IMU','RigidTray','Supports','RaisedField'):continue
        s=o.Shape.copy()
        dz=-DROP
        if o.Name=='MotorTub':
            s=s.common(box(-40,-80,-20,80,160,45)).fuse(
                moved(s.common(box(-40,-80,25+DROP,80,160,50)),z=dz)).removeSplitter()
            dz=0
        elif o.Module=='Plinth' or o.Name.startswith(('Left','Right')):dz=0
        elif o.Name in ('Slack','InlinePlugs'):dz=-2
        elif o.Name=='PadSeat':s=s.common(box(-21+REAR,-33,155,5,66,30))
        elif o.Name in ('Frame','CrownFrame'):s=trim_rear(s)
        if o.Name=='Frame':
            # Recut the side switch port 1.5 forward to ease the IMU connector turn.
            s=s.fuse(box(-9,55,102.5,18,13,23)).removeSplitter()
            s=s.cut(box(-7.5,62,102.5,18,10,23))
            s=s.cut(box(-5,53,104.3,13,12,19.4)).cut(box(-6.5,54,103,16,5.5,22))
        if o.Name=='Rocker':s=moved(s,x=1.5)
        if o.Name=='SeatedCover':
            field=moved(src.RaisedField.Shape,x=-1.5)
            s=s.cut(field)
            add('FlushField',moved(field,z=dz),'b4e3d5','Skin',65)
        add(o.Name,moved(s,z=dz),o.Tint,o.Module,o.ViewObject.Transparency)
    tray=src.RigidTray.Shape.copy()
    ref=src.Supports.Shape.Solids
    imu=moved(src.IMU.Shape,x=4.3)
    pcb=imu.Solids[0]
    holes=sorted(set((round(f.Surface.Center.y,6),round(f.Surface.Center.z,6))
                   for f in pcb.Faces if isinstance(f.Surface,Part.Cylinder)
                   and abs(f.Surface.Radius-1.55575)<.001))
    assert len(holes)==2
    def component(n,s,c,g='Carrier'):
        add(n,moved(s,z=-DROP),c,g,40 if g=='Routing' else 0)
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
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(out/'review6/B2_Compact.FCStd'))
    A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
