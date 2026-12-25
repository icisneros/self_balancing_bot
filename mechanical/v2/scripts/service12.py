"""Rev 12, local changes to the switch bay and carrier. FreeCAD dimensions in mm."""
from saddle import A,V,Part,box,out
from panel import hexagon
import os,sys
folder=out/'review12'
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

def build():
    import FreeCADGui as G
    G.showMainWindow()
    src=A.openDocument(str(out/'review11/B2_Install.FCStd'))
    d=A.newDocument('B2Service')
    groups={}
    def add(n,s,c,g,t):
        if g not in groups:groups[g]=d.addObject('App::DocumentObjectGroup',g)
        o=d.addObject('Part::Feature',n)
        o.Shape=s
        o.addProperty('App::PropertyString','Tint').Tint=c
        o.addProperty('App::PropertyString','Module').Module=g
        o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(c))
        o.ViewObject.DisplayMode='Shaded'
        o.ViewObject.Transparency=t
        groups[g].addObject(o)
    frame,keeper=switch_bay(src.Frame.Shape)
    tray,clip=cradle(src.RigidTray.Shape)
    for a in (frame,keeper,tray,clip):
        assert a.isValid() and len(a.Solids)==1
    mods=dict(Frame=frame,RigidTray=tray,Rocker=moved(src.Rocker.Shape,cx-1.5,.0188,cz-110),
              FromPack=route([(11,10,147),(11,10,137),(10,36,136),(2,39,126),(2,37,cz+5),(cx,41,cz)]),
              ToStack=route([(cx,41,cz-6),(cx,34,cz-6),(3,24,86),(4,24,71),(6,15,68)]))
    for o in src.Objects:
        if hasattr(o,'Tint'):add(o.Name,mods.get(o.Name,o.Shape.copy()),o.Tint,o.Module,o.ViewObject.Transparency)
    add('BezelKeeper',keeper,'508e96','Structure',0)
    add('RadioBridge',clip,'3ca397','Carrier',0)
    kit(add,True)
    kit(add,False)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(folder/'B2_Service.FCStd'))
    A.closeDocument(d.Name)
if __name__=='__main__':
    if not (out/'review11/B2_Install.FCStd').exists():
        from rebuild import rebuild
        rebuild(folder/'B2_Service.FCStd')
    else:
        build()
    sys.stdout.flush()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':os._exit(0)
