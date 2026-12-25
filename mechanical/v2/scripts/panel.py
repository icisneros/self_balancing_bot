"""Concept-only removable panel joint. Run with standalone FreeCAD Python."""
import FreeCAD as A,Part,math,os,sys
from forms import profile,box,V
X=V(1,0,0)
def disc(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z),X)
def hexagon(x,y,z,af,h):
    return profile(x,h,[(y+af/math.sqrt(3)*math.cos(i*math.pi/3),
                         z+af/math.sqrt(3)*math.sin(i*math.pi/3)) for i in range(6)])
def ramp(x,yz,rise):
    y=sum(p[0] for p in yz)/len(yz)
    z=sum(p[1] for p in yz)/len(yz)
    def ring(x,f):
        ps=[V(x,y+f*(u-y),z+f*(v-z)) for u,v in yz]
        return Part.makePolygon(ps+[ps[0]])
    return Part.makeLoft([ring(x,1),ring(x+rise,.73)],True,True)
def main():
    import FreeCADGui as G
    G.showMainWindow()
    from pathlib import Path
    out=Path(__file__).resolve().parents[1]/'concepts'
    src=A.openDocument(str(out/'review2/B2.FCStd'))
    for k in ['B2']:
        d=A.newDocument('Review'+k)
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
        soft=k=='B2'
        dark='1e3047'
        skin='83cbb9' if soft else dark
        bright='ffcb75' if soft else '13dadc'
        for o in src.Objects:
            if not hasattr(o,'Tint') or o.Module in ['Skin','Structure']:continue
            if not soft and o.Name.startswith(('CrownFrame','BatteryFace','Eye')):continue
            add(o.Name,o.Shape.copy(),o.Tint,o.Module,o.ViewObject.Transparency)
        frame=src.FixedFrame.Shape.copy()
        panel=src.ServiceFace.Shape.fuse(src.Inset.Shape).removeSplitter()
        if not soft:
            # A folded front and clipped shoulders on the same rear frame.
            panel=profile(12,14,[(-62,42),(62,42),(62,146),(-62,146)])
            panel=panel.makeChamfer(6,[e for e in panel.Edges if e.BoundBox.XMin>25 and e.BoundBox.ZLength>100])
            panel=panel.cut(box(10,-55,41,13,110,110))
            cap=profile(-24,50,[(-62,146),(62,146),(62,175),(39,199),(-39,199),(-62,175)])
            cap=cap.cut(box(-21,-49,149,42,98,39)).cut(box(5,-18,145,13,36,5))
            cut=box(18,-50,148,14,100,41)
            add('Roof',cap.cut(cut),'dce8ed','Crown',65)
            add('Door',cap.common(cut),dark,'Hatch',65)
            for sign in [-1,1]:
                y=sign*29
                eye=profile(-4,8,[(y-8,199),(y+8,199),(y+8,209),(y+3,214),(y-3,214),(y-8,209)])
                add('Eye',eye.cut(disc(-5,y,206,3.4,10)),bright,'Crown')
                add('Brow',profile(26,1,[(sign*u,z) for u,z in [(4,159),(44,173),(44,177),(4,163)]]),bright,'Hatch')
                for pts,c,h in [([(3,105),(52,137),(52,144),(3,144)],'90a9c4',4),
                                ([(3,98),(53,131),(53,70),(36,49),(3,67)],'d8e3eb',7),
                                ([(4,58),(26,46),(4,46)],bright,2)]:
                    add('Fold',ramp(26,[(sign*u,z) for u,z in pts],h),c,'Skin',50)
                add('Chevron',profile(26,1,[(sign*u,z) for u,z in [(3,100),(52,133),(52,135),(3,103)]]),bright,'Skin')
        else:
            pad=[(-45,48),(45,48),(45,140),(-45,140)]
            add('RaisedField',profile(26,1.5,pad,15),'b4e3d5','Skin',65)
        for sign in [-1,1]:
            # Internal stiffener on the panel. Key engages the thick side return.
            panel=panel.fuse(box(19,sign*36-1.5,52,4.2,3,84))
            panel=panel.fuse(box(9,sign*58.5-1.7,78,3.3,3.4,24))
            frame=frame.cut(box(8.6,sign*58.5-2,77.7,4,4,24.6))
            for z in [60,136]:
                y=sign*68
                ear=[(sign*u,z+v) for u,v in [(61,-10),(71,-7),(74,-4),(74,4),(71,7),(61,10)]]
                bore=disc(6,y,z,1.8,12)
                panel=panel.fuse(profile(12,4,ear)).cut(bore)
                frame=frame.fuse(profile(8,4,ear)).cut(bore)
                for x in [7.5,16]:
                    add('Washer',disc(x,y,z,3.5,.5).cut(disc(x-.1,y,z,1.6,1)),'94a8bc','Clamps')
                bolt=disc(2.5,y,z,1.5,14).fuse(disc(16.5,y,z,2.8,3))
                add('Screw',bolt.cut(hexagon(18,y,z,2.5,2)),bright,'Clamps')
                add('Locknut',hexagon(3.5,y,z,5.5,4).cut(disc(3,y,z,1.51,5)),'bac9d2','Clamps')
        add('SeatedCover',panel.removeSplitter(),skin,'Skin',72)
        add('Frame',frame.removeSplitter(),dark,'Structure',60)
        d.recompute()
        G.activeDocument().activeView().viewAxonometric()
        G.activeDocument().activeView().fitAll()
        d.saveAs(str(out/'review3'/(k+'.FCStd')))
        A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
