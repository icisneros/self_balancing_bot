"""Build a FreeCAD link assembly without modifying its four source documents."""
import FreeCAD as App
import Part
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FILE = ROOT / 'assembly' / 'V1_Chassis.FCStd'
V, R = App.Vector, App.Rotation
SOURCES = {
    'Base': ('Bottom', 'BottomEnclosure'),
    'Torso': ('Torso', 'TorsoFinished'),
    'Cap': ('Top', 'TopFinished'),
    'LeftPlate': ('MotorMount', 'Body'),
    'RightPlate': ('MotorMount', 'Body'),
}

def build():
    FILE.parent.mkdir(exist_ok=True)
    parts = {key: App.openDocument(str(ROOT/'parts'/(key+'.FCStd')))
             for key in sorted({key for key,_ in SOURCES.values()})}
    doc = App.newDocument('V1_Chassis')
    # FreeCAD requires a saved owner to resolve relative external links.
    doc.saveAs(str(FILE))
    settings = doc.addObject('App::VarSet','Layout')
    settings.addProperty('App::PropertyLength','Separation','Display',
                         'Exploded spacing in mm. Set to zero for assembly.')
    settings.Separation = 0
    group = doc.addObject('App::Part','Chassis')
    group.Label = 'V1 chassis'
    for name,(key,feature) in SOURCES.items():
        link = doc.addObject('App::Link',name)
        source = parts[key]
        link.LinkedObject = source.getObject(feature)
        link.Label = {'Base':'Bottom enclosure','Torso':'Extended torso',
                      'Cap':'Top cover','LeftPlate':'Motor mount • left',
                      'RightPlate':'Motor mount • right'}[name]
        group.addObject(link)
        if key == 'MotorMount':
            # Plate local XY is (-STL Z, STL Y). Local Z points outboard.
            left = name=='LeftPlate'
            rot = R(V(0,1,1),180) if left else R(V(1,0,0),90)
            link.LinkPlacement = App.Placement(V(),rot)
            link.setExpression('LinkPlacement.Base.y',
                               ('65 mm + ' if left else '-65 mm - ')+'Layout.Separation')
        else:
            link.LinkPlacement = App.Placement(V(0,-65,0),R(V(1,1,1),120))
            if key != 'Bottom':
                for axis,dim in [('x','ShellDepth'),('y','ShellWidth')]:
                    link.setExpression('LinkPlacement.Base.'+axis,f'-{source.Name}#Params.{dim} / 2')
                # Lower torso seam is at local Y=-19. The top seats at Y=0.
                z = ('56.5 mm + Layout.Separation' if key=='Torso' else
                     f"37.5 mm + {parts['Torso'].Name}#Params.SeamHeight + 2 * Layout.Separation")
                link.setExpression('LinkPlacement.Base.z',z)
    doc.recompute()
    assert all(obj.isValid() for obj in doc.Objects)
    assert len(group.Shape.Solids)==5
    doc.save()
    print(FILE)

if __name__=='__main__':
    build()
