"""B2 module joints and independent battery cover. Standalone FreeCAD Python."""
import FreeCAD as A,Part,os,sys
from panel import disc,hexagon,box,V
def main():
    import FreeCADGui as G
    G.showMainWindow()
    from pathlib import Path
    out=Path(__file__).resolve().parents[1]/'concepts'
    src=A.openDocument(str(out/'review3/B2.FCStd'))
    d=A.newDocument('B2Joints')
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
        if hasattr(o,'Tint') and o.Name not in ['Frame','MotorTub','CrownFrame','BatteryFace','Rocker']:
            add(o.Name,o.Shape.copy(),o.Tint,o.Module,o.ViewObject.Transparency)
    def clamp(g,x,y,z,c):
        # x is the contact plane. Hardware spans two 4 mm lugs.
        for u in [x-4.5,x+4]:
            add('FlatWasher',disc(u,y,z,3.5,.5).cut(disc(u-.1,y,z,1.6,1)),'94a8bc',g)
        bolt=disc(x-9.5,y,z,1.5,14).fuse(disc(x+4.5,y,z,2.8,3))
        add('Bolt',bolt.cut(hexagon(x+6,y,z,2.5,2)),c,g)
        add('Nut',hexagon(x-8.5,y,z,5.5,4).cut(disc(x-9,y,z,1.51,5)),'bac9d2',g)
    base=src.MotorTub.Shape.fuse(box(21,24,18,3,16,22)).removeSplitter()
    for y in (-65,55):
        base=base.fuse(box(-18,y,39,29,10,3))
    mid=src.Frame.Shape.copy()
    cap=src.CrownFrame.Shape.copy()
    hatch=src.BatteryFace.Shape.copy()
    switch=src.Rocker.Shape.copy()
    switch.translate(V(-24,-32,-29))
    switch.rotate(V(),V(0,0,1),90)
    switch.translate(V(0,62,114))
    mid=mid.cut(box(-6.5,53,104.3,13,12,19.4)).cut(box(-8,54,103,16,5.5,22))
    add('Rocker',switch,'d54831','Structure')
    # Two separate illustrative wire corridors. Stop short of terminals.
    def route(name,points,c):
        pts=[V(*p) for p in points]
        bits=[]
        for a,b in zip(pts,pts[1:]):
            bits.extend([Part.makeCylinder(1.65,(b-a).Length,a,b-a),Part.makeSphere(1.65,b)])
        add(name,bits[0].multiFuse(bits[1:]),c,'Routing',25)
    route('FromPack',[(11,10,151),(11,10,141),(10,36,140),(2,41,131),(0,39,116),(0,41,114)],'e15d30')
    route('ToStack',[(0,41,108),(0,34,108),(3,24,99),(4,24,75),(6,15,72)],'e8942a')
    def joint(lo,hi,seam,z,g):
        for side in [-1,1]:
            y=side*69
            lowY=57 if side==1 else -75
            # Cut the upper wall back locally for the upstanding lower ear.
            hi=hi.cut(box(-10,56 if side==1 else -76,seam-.1,4.3,20,z-seam+6.4))
            lower=box(-10,lowY,seam-6,4,18,z-seam+12)
            upper=box(-14,lowY,seam,4,18,z-seam+6)
            bore=disc(-16,y,z,1.8,12)
            lo=lo.fuse(lower).cut(bore)
            hi=hi.fuse(upper).cut(bore)
            # Asymmetric registration by different lengths either side.
            length=7 if side==1 else 5
            lo=lo.fuse(box(-3,side*58.5-1.5,seam-.5,length,3,3.5))
            hi=hi.cut(box(-3.3,side*58.5-1.8,seam-.1,length+.6,3.6,3.5))
            clamp(g,-10,y,z,'ed8454')
        return lo.removeSplitter(),hi.removeSplitter()
    base,mid=joint(base,mid,42,48,'LowerJoint')
    mid,cap=joint(mid,cap,146,154,'UpperJoint')
    for side in [-1,1]:
        y=side*69
        low=50.4 if side==1 else -75
        cap=cap.cut(box(18,50.3 if side==1 else -76,157.7,12,25.7,20.6))
        hole=disc(12,y,168,1.8,13)
        cap=cap.fuse(box(14,low,158,4,24.6,20)).cut(hole)
        hatch=hatch.fuse(box(18,low,158,4,24.6,20)).cut(hole)
        clamp('HatchClamps',18,y,168,'fac460')
    add('MotorTub',base,'233548','Plinth',64)
    add('Frame',mid,'1e3047','Structure',55)
    add('CrownFrame',cap.removeSplitter(),'83cbb9','Crown',62)
    add('BatteryFace',hatch.removeSplitter(),'233548','Hatch',68)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(out/'review4/B2_Assembly.FCStd'))
    A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
