"""Phase 4.9. Nominal hardware and keep-outs in assembled coordinates, mm."""
from math import sqrt, sin, cos, pi
from carrier import App, ROOT, FULL, length
from power_install import preserve_gui, item
from battery import Part, V

HARDWARE = ROOT/'assembly/V1_Fasteners.FCStd'
SPACE = ROOT/'assembly/V1_Wiring.FCStd'
Z = V(0,0,1)
BLACK = '343b47'


def hexagon(flat, h):
    r = flat / sqrt(3)
    pts = [V(r*cos(j*pi/3), r*sin(j*pi/3), 0) for j in range(6)]
    return Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(Z*h)


def button():
    # Approximate socket button head, 5.7 diameter, 1.65 high.
    crown = Part.makeSphere(3.6,V(0,0,1.95))
    blank = crown.common(Part.makeCylinder(2.85,2,V(0,0,-2)))
    return blank.cut(hexagon(2,1.25).translated(V(0,0,-2)))


def hardware(as_found=False):
    doc = App.newDocument('V1_FastenersAsFound' if as_found else 'V1_Fasteners')
    group = doc.addObject('App::Part','Hardware')
    group.Label = 'M3 hardware | missing nut location inferred' if as_found else 'M3 hardware | complete set'
    p = doc.addObject('App::VarSet','Lengths')
    group.addObject(p)
    for key,value in [('Gearbox',8),('EndPlate',12),('LowerJoint',12),('UpperJoint',12)]:
        length(p,key,value,'Under head','Kit options 8, 12, 16 or 20. Check engagement after edits.')
    head = button()
    nut = hexagon(5.5,2.4).cut(Part.makeCylinder(1.5,2.4))

    def screw(key, kind, start, direction):
        rotation = App.Rotation(Z,direction)
        def pose(distance):
            return App.Placement(start+direction*distance,rotation)
        def fixed(name, solid, distance=0):
            obj = item(group,key+name,BLACK,solid.copy())
            if name=='Nut' and kind=='EndPlate':
                obj.Finish = 'cf3434' if key=='LeftPlateRear' else 'd37524'
                obj.Label = key + ' nut | check recess'
            obj.Placement = pose(distance)
        def shaft(name,radius,start_at,height):
            o = doc.addObject('Part::Cylinder',key+name)
            o.Radius = radius
            o.Placement = pose(start_at)
            o.setExpression('Height',height)
            o.addProperty('App::PropertyString','Finish')
            o.Finish = BLACK
            group.addObject(o)
        fixed('Head',head)
        if kind == 'Gearbox':
            # The STEP represents the M3 tapped region by a plain 2.5 bore.
            # Use the mating core there only, retaining the actual tip position.
            shaft('Grip',1.5,0,'2.5 mm')
            shaft('ThreadCore',1.25,2.5,'2.85 mm')
            shaft('Tip',1.5,5.35,'Lengths.Gearbox - 5.35 mm')
        else:
            shaft('Shank',1.5,0,'Lengths.'+kind)
            if not (as_found and key=='LeftPlateRear'):
                fixed('Nut',nut,5)
    for side,sign in [('Left',1),('Right',-1)]:
        inward = V(0,-sign,0)
        for label,k in [('High',1),('Low',-1)]:
            screw(side+'Motor'+label,'Gearbox',V(0,67.5*sign,8.5*k),inward)
        for label,k in [('Front',1),('Rear',-1)]:
            screw(side+'Plate'+label,'EndPlate',V(k*10.6,sign*67.5,12.2),inward)
        for joint,top in [('LowerJoint',40),('UpperJoint',129)]:
            screw(side+joint,joint,V(0,sign*60.75,top),-Z)
    doc.recompute()
    assert group.Shape.isValid() and len(group.Shape.Solids)==40-int(as_found)
    doc.saveAs(str(HARDWARE.with_name(doc.Name+'.FCStd')))
    return group


# Rectangular free-space requirements only. Connected blocks can share faces.
# (name, min X,Y,Z, size along X,Y,Z). No electrical connectivity is implied.
ZONES = {
    'Encoder': ('309dba', [
        ('LeftExit',(-5,6,20.5),(14,6,8)),
        ('RightExit',(-9,-12,20.5),(14,6,8)),
        ('Collector',(-10,-17,28.5),(20,34,5))]),
    'Bundle': ('218f80', [
        ('InlinePlugs',(-10,-31,33.5),(20,62,10)),
        ('ServiceLoop',(-10,-44,43.5),(22,88,7.5))]),
    'Shield': ('d69330', [
        ('LowerJumpers',(6,-19.5,51),(6,34,13.978)),
        ('PowerEntry',(6.5,-30.5,51),(7,10,17.978)),
        ('LeftMotorFeed',(8,20.5,51),(5,5,47)),
        ('RightMotorFeed',(8,-53,51),(5,3.5,57)),
        ('RightBend',(8,-49.5,51),(5,5.5,5)),
        ('JumperRun',(10,-10,102.5),(5,33,9.5))]),
    'Signal': ('8671c1', [
        ('RadioTail',(-10.5,30,51),(4,16,9.96)),
        ('ImuBend',(-7,26,105),(9,18,6)),
        ('ImuReturn',(2,23,105),(8,21,6))]),
    'Power': ('cb5652', [
        ('XT60Drop',(10,-23,123),(4,6,22)),
        ('UpperCrossing',(9,-17,123),(6,48,6)),
        ('SwitchDrop',(10.5,29,96),(4,8,27)),
        ('SwitchBend',(1,29,96),(9.5,8,5)),
        ('SwitchEntry',(1,29,85),(6,8,11)),
        ('TabAllowance',(-3,32,85),(4,5,10)),
        ('LidBend',(10.5,31,123),(4,6,6))])
}


def wiring():
    doc = App.newDocument('V1_Wiring')
    group = doc.addObject('App::Part','Clearance')
    group.Label = 'Wire space | adjustable keep-outs only'
    for category,(color,zones) in ZONES.items():
        sub = doc.addObject('App::Part',category)
        group.addObject(sub)
        for name,origin,dims in zones:
            block = doc.addObject('Part::Box',name)
            block.Placement = App.Placement(V(*origin),App.Rotation())
            block.Length,block.Width,block.Height = dims
            block.addProperty('App::PropertyString','Finish')
            block.Finish = color
            sub.addObject(block)
    doc.recompute()
    doc.saveAs(str(SPACE))
    return group


if __name__=='__main__':
    groups = [('Fasteners',hardware()),('WireSpace',wiring())]
    hardware(as_found=True)
    doc = App.openDocument(str(FULL))
    for name,group in groups:
        obj = doc.getObject(name) or doc.addObject('App::Link',name)
        obj.LinkedObject = group
        obj.Label = group.Label
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    preserve_gui(FULL,doc)
