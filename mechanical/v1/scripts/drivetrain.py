"""Add the supplied Pololu components to the linked V1 chassis, in mm."""
from chassis import App, Part, ROOT, FILE, V, R
from pathlib import Path

SOURCE=ROOT.parent/'common/source/drivetrain'
OUTPUT=FILE.with_name('V1_Drivetrain.FCStd')
PARTS={
    'Motor':'25d-metal-gearmotor-34-47-encoder.step',
    'Hub':'pololu-universal-aluminum-mounting-hub-for-4mm-shaft-4-40-holes.step',
    'Wheel':'pololu-wheel-70x8mm-black.step'
}
# Normalize vendor coordinates. Origin on axle at each component's mating face.
# +Y is outboard for the left set. Radial set screw faces the shaft flat (+Z).
shaft=R(V(0,1,1),180)
wheel=R(V(0,1,0),45)*R(V(0,0,1),-90)
poses={
    'Motor':(V(30.875,0,18.375),shaft),
    'Hub':(V(0,-0.00008865467522336437,2.500088654675),shaft),
    # Raised lettering sits 0.10 mm proud of the x=2.25 web.
    'Wheel':(V(2.35,0,0),wheel)
}
def component(key):
    doc=App.newDocument('V1'+key)
    obj=doc.addObject('Part::Feature',key)
    obj.Label=key+' | '+PARTS[key].removesuffix('.step')
    obj.addProperty('App::PropertyString','SourceFile','Provenance')
    obj.SourceFile=PARTS[key]
    s=Part.read(str(SOURCE/PARTS[key]))
    assert s.isValid() and len(s.Solids)==1
    point,rot=poses[key]
    s.Placement=App.Placement(-rot.multVec(point),rot)*s.Placement
    obj.Shape=s
    doc.recompute()
    doc.saveAs(str(ROOT/'parts'/('V1'+key+'.FCStd')))
    return obj

def build():
    chassis=App.openDocument(str(FILE))
    assert chassis.Layout.Separation.Value==0
    parts={k:component(k) for k in PARTS}
    doc=App.newDocument('V1_Drivetrain')
    doc.saveAs(str(OUTPUT))
    settings=doc.addObject('App::VarSet','DriveLayout')
    settings.addProperty('App::PropertyLength','HubOutset','Axle',
                         'Outboard offset of the hub face from the shaft tip. Default flush.')
    settings.HubOutset=0
    frame=doc.addObject('App::Link','Frame')
    frame.LinkedObject=chassis.Chassis
    frame.Label='V1 chassis | five printed pieces'
    for side,sign in [('Left',1),('Right',-1)]:
        group=doc.addObject('App::Part',side+'Drive')
        for key,source in parts.items():
            obj=doc.addObject('App::Link',side+key)
            obj.LinkedObject=source
            obj.LinkTransform=True
            obj.Label=side+' '+key.lower()
            group.addObject(obj)
            obj.LinkPlacement=App.Placement(V(),R(V(0,0,1),0 if sign==1 else 180))
            y='65 mm' if key=='Motor' else '77.5 mm + DriveLayout.HubOutset'
            obj.setExpression('LinkPlacement.Base.y',f'{sign} * ({y})')
    doc.recompute()
    for ob in [frame,*doc.LeftDrive.Group,*doc.RightDrive.Group]:
        print(ob.Name,ob.State,len(ob.Shape.Solids),ob.Shape.optimalBoundingBox(False))
    doc.save()

if __name__=='__main__':
    build()
