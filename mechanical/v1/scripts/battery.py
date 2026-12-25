"""Create the parametric V1 battery and link it to the installed drivetrain."""
from drivetrain import App, Part, OUTPUT, ROOT, V
from math import hypot

BAT=ROOT/'parts/Turnigy1000.FCStd'
FULL=ROOT/'assembly/V1_Full.FCStd'
SLOPE=.72  # Same fixed roof profile as upper.py.

def pack():
    doc=App.newDocument('Turnigy1000')
    p=doc.addObject('App::VarSet','Pack')
    for key,value in [('PackLength',77),('PackHeight',33),('PackDepth',20)]:
        p.addProperty('App::PropertyLength',key,'Envelope')
        setattr(p,key,value)
    p.addProperty('App::PropertyMass','PackMass','Electrical','Complete pack including leads')
    p.PackMass='0.087 kg'
    p.addProperty('App::PropertyString','Rating','Electrical')
    p.Rating='3S1P | 11.1 V | 1000 mAh | 20C continuous | 30C for 10 s'
    p.addProperty('App::PropertyString','Connections','Electrical')
    p.Connections='XT60 discharge (as installed), JST-XH balance | flexible leads and plugs excluded'
    box=doc.addObject('Part::Box','Envelope')
    for axis,dim,key in [('x','Length','PackDepth'),('y','Width','PackLength'),('z','Height','PackHeight')]:
        box.setExpression(dim,'Pack.'+key)
        box.setExpression('Placement.Base.'+axis,'-Pack.'+key+' / 2')
    doc.recompute()
    body=doc.addObject('Part::Fillet','BatteryBody')
    body.Label='Turnigy 1000 mAh 3S 20C | pack body'
    body.Base=box
    # Approximate wrap corners only. Verify fit against the full sharp box.
    body.Edges=[(i,2.,2.) for i in (1,3,5,7)]
    box.Visibility=False
    doc.recompute()
    assert body.Shape.isValid() and len(body.Shape.Solids)==1
    doc.saveAs(str(BAT))
    return body

def build():
    drive=App.openDocument(str(OUTPUT))
    frame=drive.Frame.LinkedObject
    chassis=frame.Document
    top=chassis.Cap.LinkedObject.Document
    body=pack()
    doc=App.newDocument('V1_Full')
    doc.saveAs(str(FULL))
    layout=doc.addObject('App::VarSet','BatteryLayout')
    layout.addProperty('App::PropertyLength','RoofGap','Placement','Minimum normal gap to sloped roof')
    layout.RoofGap=1
    layout.addProperty('App::PropertyLength','LowerBy','Placement','Additional vertical drop from upper position')
    layout.LowerBy=0
    for name,src in [('Chassis',frame),('LeftDrive',drive.LeftDrive),('RightDrive',drive.RightDrive),('Battery',body)]:
        obj=doc.addObject('App::Link',name)
        obj.LinkedObject=src
        obj.Label=src.Label
    # The cap origin sits on the upper seam. Limit by both the flat and inclined roof.
    t=top.Name+'#Params.'
    p=body.Document.Name+'#Pack.'
    gap='BatteryLayout.RoofGap'
    slope=f'{t}RoofDrop - ({t}ShellWidth - {p}PackLength) * {SLOPE/2} + ({t}Wall + {gap}) * {hypot(1,SLOPE)}'
    expr=(f'{chassis.Name}#Cap.LinkPlacement.Base.z + {t}CapHeight - '
          f'max({t}Wall + {gap}; {slope}) - {p}PackHeight / 2 - BatteryLayout.LowerBy')
    obj.setExpression('LinkPlacement.Base.z',expr)
    doc.recompute()
    for o in doc.Objects:
        assert o.isValid(),(o.Name,o.State)
        if o.TypeId=='App::Link':print(o.Name,len(o.Shape.Solids),o.Shape.optimalBoundingBox(False))
    doc.save()

if __name__=='__main__':
    build()
