"""Run with FreeCAD GUI Python, QT_QPA_PLATFORM=offscreen. Geometry in mm."""
import FreeCAD as App, Part
def main():
    import FreeCADGui as Gui
    Gui.showMainWindow()
    from pathlib import Path
    import sys,json
    V=App.Vector
    root=Path(__file__).resolve().parents[1]
    out=root/'concepts'
    # width, depth, cap seam, shell colour
    cases=dict(B=(124,48,146,'28609a'))
    dark='293e54'
    light='c4d5dc'
    gold='f2b648'
    def box(x,y,z,a,b,c):
        return Part.makeBox(a,b,c,V(x,y,z))
    def cyl(r,l,p,axis):
        return Part.makeCylinder(r,l,V(*p),V(*axis))
    def rounded(x,y,z,a,b,c,r):
        s=box(x,y,z,a,b,c)
        return s.makeFillet(r,[e for e in s.Edges if abs(e.Length-c)<1e-6 and e.BoundBox.ZLength>0])
    def add(name,s,col,group,glass=0):
        o=doc.addObject('Part::Feature',name)
        o.Shape=s
        o.addProperty('App::PropertyString','Module').Module=group
        o.addProperty('App::PropertyString','Tint').Tint=col
        o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(col))
        o.ViewObject.Transparency=glass
        o.ViewObject.DisplayMode='Shaded'
        groups[group].addObject(o)
    doc=groups=None
    def build(k,w,d,h,color):
        nonlocal doc,groups
        doc=App.newDocument('Study'+k)
        groups={n:doc.addObject('App::DocumentObjectGroup',n) for n in
                'RunningGear Plinth Structure Skin Carrier Crown Hatch Cell Routing'.split()}
        a,b=d/2,w/2
        for side in ['Left','Right']:
            drive=src.getObject(side+'Drive').LinkedObject.Document
            for n,c in zip(['Wheel','Motor','Hub'],['26313c','95a7b3',gold]):
                add(side+n,drive.getObject(side+n).Shape,c,'RunningGear')
        # Open-top motor tub and removable end plates.
        base=rounded(-24,-65,-16,48,130,58,4).cut(box(-21,-62.5,-13.5,42,125,59))
        base=base.cut(cyl(13.3,140,(0,-70,0),(0,1,0)))
        switch=src.PowerSwitch.Shape.copy()
        switch.rotate(V(),V(0,0,1),-90)
        switch.translate(V(24-56.25,32,29-93))
        base=base.cut(box(17,25,18.5,12,14,21))
        add('Rocker',switch,'c64a36','RunningGear')
        for sign in (-1,1):
            plate=box(-22,65 if sign>0 else -67.5,-15,44,2.5,37)
            plate=plate.cut(cyl(5,140,(0,-70,0),(0,1,0)))
            for z in (-8.5,8.5):
                plate=plate.cut(cyl(1.8,140,(0,-70,z),(0,1,0)))
            for x in (-16,16):
                hole=cyl(1.8,140,(x,-70,16),(0,1,0))
                base=base.cut(hole)
                plate=plate.cut(hole)
                add('BoltHead',cyl(2.9,1.6,(x,sign*67.5,16),(0,sign,0)),gold,'Plinth')
            add('EndPlate',plate,color,'Plinth',62)
        add('MotorTub',base,dark,'Plinth',72)
        add('InlinePlugs',box(-8,-31,36,12,62,10),'be8acc','Routing',45)
        add('Slack',box(-11,-44,47,20,88,9),'9063b2','Routing',48)
        # Openings for USB and service. Split a common shell into independent parts.
        shell=rounded(-a,-b,42,d,w,h-42,5).cut(rounded(3-a,3-b,41,d-6,w-6,h-40,2))
        top=h-4
        shell=shell.cut(box(-11,-b-1,top-30,16,8,16))
        if k=='A':
            add('LoadSleeve',shell,color,'Structure',76)
        elif k=='B':
            # Broad back web, deep edge returns and replaceable face.
            cut=box(a-7,-b-2,42,d,w+4,h-42)
            add('BackAndPosts',shell.cut(cut),color,'Structure',65)
            face=shell.common(cut)
            add('FacePanel',face,light,'Skin',80)
            for y in (-b+2,b-6):
                add('PostTrim',box(a,y,43,1,4,h-44),color,'Skin',65)
        elif k=='C':
            cut=box(-a-1,-b-1,42,d+2,8,h-42)
            add('Bridge',shell.cut(cut),light,'Structure',80)
            add('DrawerEnd',shell.common(cut),color,'Skin',60)
            for z in (43,h-7):
                add('Sill',box(a,-b,z,1,w,6),color,'Structure',65)
        else:
            cut=box(-17,-b-2,42,d,w+4,h-42)
            add('RearPan',shell.cut(cut),dark,'Structure',70)
            add('WrapDoor',shell.common(cut),color,'Skin',80)
            for z in (49,85,121):
                add('Hinge',cyl(4,23,(-17,b+4,z),(0,0,1)),gold,'Skin')
        add('RigidTray',box(-15,-52.5,top-82,3,105,82),gold,'Carrier')
        e=src.Electronics.LinkedObject.Document
        for n,c in zip(['Supports','RedBoard','MotorShield','IMU','Bluetooth'],
                       ['dfad56','bf4342','196899','1ba88e','25816b']):
            s=e.getObject(n).Shape.copy()
            s.translate(V(-12,-52.5,top-(5 if n=='Bluetooth' else 0)))
            add(n,s,c,'Carrier')
        # Cap shell with two structural eyes outside the pack path.
        cap=rounded(-a,-b,h,d,w,48,6).cut(rounded(3-a,3-b,h+3,d-6,w-6,46,3))
        cap=cap.cut(box(5,-18,h-1,13,36,5))
        if k=='A':
            add('Cup',cap,dark,'Crown',75)
            add('TopHatch',rounded(-a,-b,h+48,d,w,3,5),color,'Hatch',70)
        else:
            cut=box(a-7,-b-1,h+3,10,w+2,48)
            add('Cradle',cap.cut(cut),dark,'Crown',72)
            add('PackDoor',cap.common(cut),color,'Hatch',75)
            add('BridgeRoof',rounded(-a,-b,h+48,d,w,3,5),dark,'Crown',72)
        for sign in (-1,1):
            y=sign*(b+6)
            eye=box(-4,y-6,h+32,8,12,24).cut(cyl(3,10,(-5,y,h+50),(1,0,0)))
            add('TetherEye',eye,color,'Crown')
        for n,c in [('Battery','3388db'),('BatteryHarness',gold),('UsbSidePad','657889'),('SwitchSidePad','657889')]:
            s=src.getObject(n).Shape.copy()
            s.translate(V(0,0,h+24-148))
            add(n,s,c,'Cell' if 'Pad' not in n else 'Crown')
        add('PadSeat',box(3-a,-32,h+10,a-19.5,64,28),light,'Crown')
        doc.recompute()
        Gui.activeDocument().activeView().viewAxonometric()
        Gui.activeDocument().activeView().fitAll()
        doc.saveAs(str(out/(k+'.FCStd')))
        App.closeDocument(doc.Name)

    if '--check' not in sys.argv:
        src=App.openDocument(str(root.parent/'v1/assembly/V1_Full.FCStd'))
        for k,args in cases.items():
            build(k,*args)
        App.closeDocument(src.Name)
        for name in list(App.listDocuments()):
            App.closeDocument(name)
    else:
        result={}
        for k in cases:
            doc=App.openDocument(str(out/(k+'.FCStd')))
            parts=[o for o in doc.Objects if hasattr(o,'Tint')]
            hits=[]
            for i,o in enumerate(parts):
                assert o.Visibility and o.Shape.isValid() and o.Shape.Solids,o.Name
                for p in parts[:i]:
                    if p.Shape.BoundBox.intersect(o.Shape.BoundBox):
                        v=o.Shape.common(p.Shape).Volume
                        if v>0.001: hits.append([o.Name,p.Name,round(v,4)])
            result[k]=dict(objects=len(parts),overlaps_mm3=hits)
            print(k,result[k],flush=True)
            App.closeDocument(doc.Name)
        (root/'analysis/screen.json').write_text(json.dumps(result,indent=2)+'\n')

if __name__=='__main__':
    main()
    # Standalone macOS offscreen Qt can segfault during interpreter teardown
    # after closing linked source files. Only bypass teardown after success.
    import os,sys
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
