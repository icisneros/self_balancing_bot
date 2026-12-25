"""Phase 4.8 retrofit for the populated V1 assembly. Distances in mm."""
from carrier import App, ROOT, FULL, PACKAGE, length
from battery import Part, V
from math import sqrt
from zipfile import ZipFile, ZIP_DEFLATED

KIT = ROOT/'parts/TurnigyHarness.FCStd'
X, Y, Z = V(1,0,0), V(0,1,0), V(0,0,1)


def preserve_gui(path, doc):
    # Preserve the existing camera and link colors on headless saves.
    with ZipFile(path) as old:
        records = {k:old.read(k) for k in old.namelist()
                   if k.startswith(('GuiDocument','ShapeAppearance','LineColorArray','PointColorArray'))}
    doc.save()
    with ZipFile(path,'a',ZIP_DEFLATED) as z:
        for key,data in records.items():
            if key not in z.namelist():
                z.writestr(key,data)


def item(group, name, color, shape):
    f = group.Document.addObject('Part::Feature',name)
    f.Shape = shape
    f.addProperty('App::PropertyString','Finish')
    f.Finish = color
    group.addObject(f)
    assert f.Shape.isValid() and f.Shape.Solids, name
    return f


def mounts(doc):
    if doc.getObject('MaleStud'):
        return
    p = doc.BoardLayout
    length(p,'SpacerBody',5,'Mounting','Geekworm M2.5 x 5+5 hex body')
    length(p,'GlueLift',0,'Mounting','Additional net height above foam, unmeasured')
    p.setExpression('BoardStandoffHeight','SpacerBody + GlueLift')
    doc.Supports.Label = 'Geekworm M2.5 × 5+5 | posts, studs and nuts'
    for post in list(doc.Supports.Group):
        post.setExpression('Height','BoardLayout.SpacerBody')
        post.setExpression('Placement.Base.x','BoardLayout.GlueLift')
        # Smooth major-diameter thread envelope. The female end is glued down.
        y,z = post.Placement.Base.y,post.Placement.Base.z
        stud = item(doc.Supports,'MaleStud','c89639',Part.makeCylinder(1.25,5,V(0,y,z),X))
        stud.setExpression('Placement.Base.x','BoardLayout.BoardStandoffHeight')
        # Estimated nut 4 across flats, 2 thick, with through clearance.
        points = [V(0,y+a,z+b/sqrt(3)) for a,b in
                  [(0,4),(2,2),(2,-2),(0,-4),(-2,-2),(-2,2),(0,4)]]
        nut = Part.Face(Part.makePolygon(points)).extrude(X*2)
        nut = nut.cut(Part.makeCylinder(1.25,2,V(0,y,z),X))
        obj = item(doc.Supports,'RetainingNut','afb8bf',nut)
        obj.setExpression('Placement.Base.x','BoardLayout.BoardStandoffHeight + 1.6 mm')
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)


def harness():
    # Local origin at pack center. +Y is the inferred cable exit end.
    d = App.newDocument('TurnigyHarness')
    group = d.addObject('App::Part','Harness')
    group.Label = 'XT60 pair and JST-XH balance lead | proposed routing'
    # A single beveled side pair keys the two mating housings.
    for name,start,color in [('XT60Robot',-9,'e59e29'),('XT60Battery',7,'ffbe3b')]:
        outline = [(10.4,-14),(10.4,-2),(12.4,0),(18.6,0),(18.6,-16),(12.4,-16),(10.4,-14)]
        pts = [V(x,start,z) for x,z in outline]
        body = Part.Face(Part.makePolygon(pts)).extrude(Y*16)
        item(group,name,color,body)
    # Four separate balance wires, packing the plug against the opposite wall.
    plug = Part.makeBox(6,9,12,V(11.5,-13,4))
    for i in range(4):
        plug = plug.cut(Part.makeBox(2,4,1.8,V(13.5,-14,5.35+2.5*i)))
    item(group,'JSTXH','efede2',plug)

    def return_lead(name, color, start, z, r, end):
        # Straight run out of the wrapper, tangent half-circle, then return.
        x = 14.5
        radius = (x-start)/2
        a,b = V(start,38.5,z), V(start,40,z)
        c = V(x,40,z)
        arc = Part.Arc(b,V(start+radius,40+radius,z),c).toShape()
        path = Part.Wire([Part.makeLine(a,b),arc,Part.makeLine(c,V(x,end,z))])
        profile = Part.Wire([Part.makeCircle(r,a,Y)])
        item(group,name,color,path.makePipeShell([profile],True,False))

    for z,col in [(-12,'c53340'),(-4,'282e39')]:
        return_lead('DischargeLead',col,2.5,z,1.6,23)
        # Short robot-side pigtails stop at the interface to the torso harness.
        item(group,'RobotPigtail',col,Part.makeCylinder(1.6,8,V(14.5,-9,z),-Y))
    for i,col in enumerate(('292f39','c53642','edb22a','f4f1e9')):
        return_lead('BalanceLead',col,5.5,6.25+2.5*i,.65,-4)
    d.recompute()
    assert group.Shape.isValid()
    d.saveAs(str(KIT))
    return group


def install(doc, cables):
    layout = doc.BatteryLayout
    for name in ('RoofGap','LowerBy'):
        if name in layout.PropertiesList:
            doc.Battery.setExpression('LinkPlacement.Base.z',None)
            layout.removeProperty(name)
    for name,value,tip in [('RimRecess',5,'Opening rim to lower pack face'),
                           ('PadGap',4,'Compressed hook and loop, rail side'),
                           ('PadSpacing',35,'Estimated center spacing along the pack'),
                           ('PadWidth',18,'Estimated along Y'),('PadHeight',20,'Estimated along Z')]:
        if name not in layout.PropertiesList:
            length(layout,name,value,'Installed',tip)
    frame = doc.Chassis.LinkedObject.Document
    cap = frame.Cap.LinkedObject.Document.Name+'#Params.'
    pack = doc.Battery.LinkedObject.Document.Name+'#Pack.'
    seat = frame.Name+'#Cap.LinkPlacement.Base.'
    wall = f'{seat}x + {cap}Wall'
    x = wall + f' + BatteryLayout.PadGap + {pack}PackDepth / 2'
    z = f'{seat}z + BatteryLayout.RimRecess + {pack}PackHeight / 2'
    link = doc.getObject('BatteryHarness') or doc.addObject('App::Link','BatteryHarness')
    link.LinkedObject = cables
    link.Label = cables.Label
    for obj in (doc.Battery,link):
        obj.setExpression('LinkPlacement.Base.x',x)
        obj.setExpression('LinkPlacement.Base.z',z)
    for key,sign in [('UsbSidePad','-'),('SwitchSidePad','')]:
        pad = doc.getObject(key) or doc.addObject('Part::Box',key)
        if 'Finish' not in pad.PropertiesList:
            pad.addProperty('App::PropertyString','Finish')
        pad.Finish = 'b7c7bf'
        for prop,expr in [('Length','BatteryLayout.PadGap'),('Width','BatteryLayout.PadWidth'),
                          ('Height','BatteryLayout.PadHeight'),('Placement.Base.x',wall),
                          ('Placement.Base.y',sign+'BatteryLayout.PadSpacing / 2 - Width / 2'),
                          ('Placement.Base.z',z+' - Height / 2')]:
            pad.setExpression(prop,expr)
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    print('Pack',doc.Battery.Shape.BoundBox,'harness',link.Shape.BoundBox)


if __name__=='__main__':
    e = App.openDocument(str(PACKAGE))
    mounts(e)
    preserve_gui(PACKAGE,e)
    group = harness()
    doc = App.openDocument(str(FULL))
    install(doc,group)
    preserve_gui(FULL,doc)
