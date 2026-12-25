"""Review 02. Standalone FreeCAD Python, based on the saved B package."""
import FreeCAD as A, Part, os, sys
V=A.Vector
box=lambda x,y,z,a,b,c: Part.makeBox(a,b,c,V(x,y,z))
def profile(x,depth,points,r=0,edge=0):
    pts=[V(x,y,z) for y,z in points]
    s=Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(depth,0,0))
    if r:
        s=s.makeFillet(r,[e for e in s.Edges if e.BoundBox.XLength>depth-.01])
    if edge:
        s=s.makeFillet(edge,[e for e in s.Edges if e.BoundBox.XLength<.001])
    return s

def main():
    import FreeCADGui as G
    G.showMainWindow()
    from pathlib import Path
    folder=Path(__file__).resolve().parents[1]/'concepts'
    src=A.openDocument(str(folder/'B.FCStd'))
    for k,body,accent in [('B2','81c9bb','fcda89')]:
        d=A.newDocument('Form'+k)
        groups={}
        def add(n,s,c,g,t=0):
            if g not in groups: groups[g]=d.addObject('App::DocumentObjectGroup',g)
            o=d.addObject('Part::Feature',n)
            o.addProperty('App::PropertyString','Tint').Tint=c
            o.addProperty('App::PropertyString','Module').Module=g
            o.Shape=s
            o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(c))
            o.ViewObject.DisplayMode='Shaded'
            o.ViewObject.Transparency=t
            groups[g].addObject(o)
        ink='233548'
        for o in src.Objects:
            if not hasattr(o,'Tint'):continue
            if o.Module in ('Structure','Skin','Hatch') or o.Name.startswith(('Cradle','BridgeRoof','TetherEye')):continue
            c=ink if o.Name.startswith(('MotorTub','EndPlate')) else o.Tint
            add(o.Name,o.Shape.copy(),c,o.Module,o.ViewObject.Transparency)
        if k=='B1':
            mid=[(-65,42),(65,42),(65,61),(59,126),(59,146),(-59,146),(-59,126),(-65,61)]
            cap=[(-59,146),(59,146),(59,181),(41,197),(-41,197),(-59,181)]
            split=15
            inset=[(-54,51),(54,51),(54,66),(48,136),(-48,136),(-54,66)]
        elif k=='B2':
            mid=[(-62,42),(62,42),(62,146),(-62,146)]
            cap=[(-62,146),(62,146),(62,200),(-62,200)]
            split=12
            inset=[(-49,49),(49,49),(49,139),(-49,139)]
        else:
            mid=[(-65,42),(65,42),(61,90),(65,146),(-65,146),(-61,90)]
            cap=[(-65,146),(65,146),(59,195),(-42,203),(-61,187)]
            split=9
            inset=[(-53,52),(52,52),(48,96),(52,130),(-51,139),(-48,90)]
        def shell(points,cap=False):
            low=146 if cap else 42
            s=profile(-24,50,points)
            if cap and k=='B2':
                s=s.makeFillet(24,[e for e in s.Edges if e.BoundBox.XLength>49 and e.BoundBox.ZMin>199])
            edges=[e for e in s.Edges if e.BoundBox.XLength<.001 and e.BoundBox.ZLength>1]
            # Round vertical returns. Include upper shoulder edges for the crown.
            if cap: edges=[e for e in s.Edges if e.BoundBox.XLength<.001 and e.BoundBox.ZMax>147]
            s=s.makeFillet({'B1':4,'B2':11,'D1':6}[k],edges)
            if cap:
                # Hollow to a common pack clearance. Leave structural shoulders.
                s=s.cut(box(-21,-50,149,42,100,39))
                s=s.cut(box(5,-18,145,13,36,5))
                # Separate hatch through the front, leaving load-bearing cheeks.
                cutter=box(18,-51,148,14,102,41)
                add('CrownFrame',s.cut(cutter),body if k=='B2' else ink,'Crown',68)
                add('BatteryFace',s.common(cutter),ink if k=='B2' else body,'Hatch',68)
                return
            s=s.cut(box(-21,-55,40,44,110,110))
            s=s.cut(box(-11,-70,112,16,20,16))
            cutter=box(split,-80,41,40,160,106)
            add('FixedFrame',s.cut(cutter),ink,'Structure',60)
            panel=s.common(cutter)
            # Shallow field recessed into a three millimeter skin.
            field=profile(25,3,inset,18 if k=='B2' else 2)
            add('ServiceFace',panel.cut(field),body,'Skin',75)
            add('Inset',panel.common(field),('bdced6' if k=='B1' else 'b6e1d6' if k=='B2' else '36507b'),'Skin',78)
        shell(mid)
        shell(cap,True)
        for y in (-32,32):
            # Eyes extend from local roof, avoiding the hatch.
            z=197 if k=='B1' else 200 if k=='B2' else 195+(59-y)*8/101
            anchor=201 if k=="D1" else z
            lug=box(-4,y-8,z-3,8,16,14+anchor-z).fuse(Part.makeCylinder(8,8,V(-4,y,anchor+9),V(1,0,0)))
            lug=lug.cut(Part.makeCylinder(3.5,10,V(-5,y,anchor+9),V(1,0,0)))
            lug=lug.cut(next(o.Shape for o in groups['Crown'].Group if o.Name=='CrownFrame'))
            add('Eye',lug,accent,'Crown')
        # Release marks denote provisional fastener locations, not actual screws.
        for y in ((-51,) if k=='D1' else (-51,51)):
            for z in (59,130):
                add('ReleaseMark',Part.makeCylinder(2.6,.7,V(26,y,z),V(1,0,0)),accent,'Skin')
        if k=='D1':
            for z in (46,83,120):
                add('Pivot',Part.makeCylinder(4,21,V(9,69,z)),accent,'Structure')
        # Illustrative fixed-side routing corridors. Ends stop short of real terminations.
        for i,(y,high,c) in enumerate([(-51,84,'d7593f'),(-47,82,'32394c'),(24,116,'078684'),(28,112,'f79a3c'),(46,77,'6d68ae')]):
            pts=[V(11,y*.87,45),V(13,y*.87,57),V(15,y,67),V(16,y,high)]
            pieces=[]
            for a,b in zip(pts,pts[1:]):
                pieces.extend([Part.makeCylinder(1.15,(b-a).Length,a,b-a),Part.makeSphere(1.15,b)])
            s=pieces[0].multiFuse(pieces[1:])
            add('Route',s,c,'Routing')
        add("USBGripEnvelope",box(-9,-94,114,12,39,12),"738594","Routing",48)
        d.recompute()
        G.activeDocument().activeView().viewAxonometric()
        G.activeDocument().activeView().fitAll()
        d.saveAs(str(folder/'review2'/(k+'.FCStd')))
        A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
