"""Review 07 retention study using the owner's kit lengths and trial head envelopes."""
from b2_recess import A,Part,V,disc,box,out,Y,axes
from panel import hexagon
import sys,os
mounts=[(-35,61),(14,61),(-10,135.5)]
def main():
    import FreeCADGui as G
    G.showMainWindow()
    src=A.openDocument(str(out/'review6/B2_Compact.FCStd'))
    d=A.newDocument('Retention')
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
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Module in axes or o.Name in ('MotorTub','CrownFrame','Frame','RigidTray','UsbSidePad','SwitchSidePad','PadSeat'):continue
        s=o.Shape.copy()
        if o.Name=="Bluetooth":s.translate(V(0,-5,0))
        if o.Name=="Bluetooth":add("RadioSocket",box(-10.2,24.88,60.46,2.8,15.24,10).cut(s),"506076","Routing",35)
        add(o.Name,s,o.Tint,o.Module,o.ViewObject.Transparency)
    def bolt(g,y,z,back,front,length,reverse=False):
        # M3 shank with trial 5.7 x 1.8 button head, 5.5 AF nut and 7 OD washers.
        for x in (back-.5,front):
            add('Washer',disc(x,y,z,3.5,.5).cut(disc(x-.1,y,z,1.6,.8)),'94a8bc',g)
        h=back-.5 if reverse else front+.5
        n=front+.5 if reverse else back-2.9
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
    # Bridge with a 2 mm threading space behind it. Two soft patches in front.
    seat=box(-19,-37,152,4.5,74,28).cut(box(-20,-33,151,3,14,30))
    cap=cap.fuse(seat)
    for y in [-26.5,8.5]:
        add('HookLoopPad',box(-14.5,y,156,2,18,20),'738699','Crown')
    for y in [-16,8]:
        cap=cap.fuse(box(-11,y,145,12,8,3))
        add('FloorPad',box(-11,y,148,12,8,1.5),'788e97','Crown')
    for sign in [-1,1]:
        cap=cap.fuse(box(-19,40 if sign>0 else -44,150,14,4,32))
        add('SidePad',box(-12,38.9 if sign>0 else -40,151,7,1.1,30),'738699','Crown')
    # XZ section of a low-profile one-wrap tie. Ends are represented by an overlap.
    def belt(x0,x1,z0,z1,r):
        s=box(x0,-32,z0,x1-x0,12,z1-z0)
        return s.makeFillet(r,[e for e in s.Edges if e.BoundBox.YLength>11.9])
    band=belt(-18.5,9.5,148.5,183.5,2).cut(belt(-17.5,8.5,149.5,182.5,1))
    add('Tie',band,'ee843d','Strap')
    add('SoftFacing',box(7.5,-32,151,1,12,30),'a35030','Strap')
    add('Overlap',box(9.5,-32,153,1,12,26),'f6bd4c','Strap')
    add('MotorTub',base,'233548','Plinth',64)
    add('Frame',mid.removeSplitter(),'1e3047','Structure',55)
    add('RigidTray',tray.removeSplitter(),'f2b648','Carrier')
    add('CrownFrame',cap.removeSplitter(),'83cbb9','Crown',62)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(out/'review7/B2_Retention.FCStd'))
    A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
