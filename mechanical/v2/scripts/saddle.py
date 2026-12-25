"""B2 selection and separate, optional motor support study. Dimensions in mm."""
from b2_recess import A,V,Part,box,out
import sys,os
folder=out/'review10'
station=24
width=4
radius=12.2
gap=.5
def detail(sign):
    y=station*sign-width/2
    def cylinder(r):
        return Part.makeCylinder(r,width,V(0,y,0),V(0,1,0))
    web=box(-16,y,-13.5,32,width,12).cut(cylinder(radius+gap))
    pad=cylinder(radius+gap).cut(cylinder(radius)).common(box(-8,y,-14,16,width,10))
    slot=box(-6 if sign>0 else -10,62 if sign>0 else -66,6,16,4,15.5)
    slot=slot.makeFillet(1.5,[e for e in slot.Edges if e.BoundBox.YLength>3])
    return web,pad,slot
def pocket(x,y,z,a,b,c,axis=0,r=3):
    s=box(x,y,z,a,b,c)
    return s.makeFillet(r,[e for e in s.Edges if
                           (e.BoundBox.XLength,e.BoundBox.YLength)[axis]>.01])
def cover(doc):
    s=doc.SeatedCover.Shape.fuse(doc.FlushField.Shape).removeSplitter()
    for y in (-32,2):
        for z in (50,70,94,114):
            s=s.cut(pocket(22,y,z,1.9,30,16))
    for z in (66,110):
        s=s.fuse(box(19,-36,z,4,72,3))
    s=s.fuse(box(20,-36,88,3,72,3))
    s=s.fuse(box(20,-1.5,46,3,3,88))
    for side in (-1,1):
        s=s.cut(pocket(16,54 if side>0 else -62,74,5,8,46,1,2))
    return s.removeSplitter().cut(doc.FlushField.Shape).removeSplitter()
def main():
    import FreeCADGui as G
    G.showMainWindow()
    old=A.openDocument(str(out/'review8/B2_Bay.FCStd'))

    d=A.newDocument('Saddle')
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
    for o in old.Objects:
        if not hasattr(o,'Tint'):continue
        s=o.Shape.copy()
        if o.Name=='SeatedCover':
            s=cover(old)
        if o.Name=='MotorTub':
            for sign in (1,-1):
                web,pad,slot=detail(sign)
                add('LeftLiner' if sign>0 else 'RightLiner',pad,'f79834','Pads',0)
                s=s.cut(slot).fuse(web).removeSplitter()
            assert s.isValid() and len(s.Solids)==1
        add(o.Name,s,o.Tint,o.Module,o.ViewObject.Transparency)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(folder/'trial/B2_Saddle.FCStd'))
    A.closeDocument(d.Name)
if __name__=='__main__':
    main()
    sys.stdout.flush()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':os._exit(0)
