"""Zupayipa snap-in rocker. Origin at outer mounting plane, +Y outward."""
from carrier import App, ROOT, FULL, length
from battery import Part, V
from zipfile import ZipFile, ZIP_DEFLATED

SWITCH = ROOT / 'parts/ZupayipaRocker.FCStd'


def part():
    doc = App.newDocument('ZupayipaRocker')
    group = doc.addObject('App::Part','RockerSwitch')
    group.Label = 'Zupayipa rocker | O toward wheels'
    p = doc.addObject('App::VarSet','Dims')
    group.addObject(p)
    for key, inches in [('BodyWidth',.49),('BodyHeight',.63),('BodyDepth',.43),
                        ('ClipSpan',.75),('FlangeWidth',.59),('FlangeHeight',.82),
                        ('FlangeBand',.078)]:
        length(p,key,25.4*inches,'Drawing',f'{inches} inch nominal')
    for key, mm in [('ClipShoulder',2.6),('TabPitch',6)]:
        length(p,key,mm,'Estimated')
    def add(name, color, shape=None):
        obj = doc.addObject('Part::Feature' if shape is not None else 'Part::Box',name)
        if shape is not None:
            obj.Shape = shape
        obj.addProperty('App::PropertyString','Finish')
        obj.Finish = color
        group.addObject(obj)
        return obj

    def block(name, dims, pos, color='252b35'):
        obj = add(name,color)
        for key,expr in zip(('Length','Width','Height','Placement.Base.x',
                             'Placement.Base.y','Placement.Base.z'),dims+pos):
            obj.setExpression(key,expr)
        return obj

    block('Housing',('Dims.BodyWidth','Dims.BodyDepth','Dims.BodyHeight'),
          ('-Length/2','-Width','-Height/2'))
    block('Bezel',('Dims.FlangeWidth','Dims.FlangeBand','Dims.FlangeHeight'),
          ('-Length/2','0 mm','-Height/2'))
    # Installed shoulders expand behind the wall. Spring movement is not modeled.
    for sign,name in [(1,'Upper'),(-1,'Lower')]:
        block(name+'Clip',('6 mm','Dims.BodyDepth - Dims.ClipShoulder - 2 mm',
                           '(Dims.ClipSpan - Dims.BodyHeight)/2'),
              ('-Length/2','-Dims.ClipShoulder - Width',
               'Dims.BodyHeight/2' if sign>0 else '-Dims.ClipSpan/2'),'343b45')
        block(name+'Neck',('6 mm','Dims.ClipShoulder','(Dims.ClipSpan - Dims.BodyHeight)/2 - 0.15 mm'),
              ('-Length/2','-Width','Dims.BodyHeight/2' if sign>0 else '-Dims.BodyHeight/2 - Height'),
              '343b45')
    # The shallow bevel and concave paddle profile are traced approximations.
    def rim(w,h,y):
        return Part.makePolygon([V(x*w/2,y,z*h/2) for x,z in
                                 [(-1,-1),(-1,1),(1,1),(1,-1),(-1,-1)]])
    bevel = Part.makeLoft([rim(14.986,20.828,0),rim(12.3,17.5,1)],True)
    bevel = bevel.cut(Part.makeBox(9.4,3,15,V(-4.7,-1,-7.5)))
    # The O end projects farther outward. The two symbols follow the curved face.
    stock = Part.makeBox(9,6,14.4,V(-4.5,0,-7.2))
    def curve(radius):
        return Part.makeCylinder(radius,12,V(-6,24,4.8),V(1,0,0))
    paddle = stock.cut(curve(23))
    ink = stock.common(curve(23)).cut(curve(22.9))
    circle = Part.makeCylinder(1.37,7,V(0,0,-3.4),V(0,1,0)).cut(
             Part.makeCylinder(.97,7,V(0,0,-3.4),V(0,1,0)))
    for name,shape,color in [('Bevel',bevel,'232732'),('Paddle',paddle,'404451'),
                             ('OffMark',ink.common(circle),'ffffff'),
                             ('OnMark',ink.common(Part.makeBox(2.8,7,.45,V(-1.4,0,3.2))),'ffffff')]:
        o = add(name,color,shape)
        o.setExpression('Placement.Base.y','Dims.FlangeBand')
    for i,label in enumerate(('Center','Lower')):
        # Two 4.8 wide slotted solder tabs and rectangular insulating bosses.
        z = '0 mm' if not i else '-Dims.TabPitch'
        block(label+'Boss',('6 mm','1.6 mm','2.4 mm'),
              ('-Length/2','-Dims.BodyDepth - Width',z+' - Height/2'))
        blade = Part.makeBox(4.8,6.4,.55,V(-2.4,-6.4,-.275))
        slot = Part.makeBox(1.3,2,.9,V(-.65,-5,-.45))
        for y in (-5,-3):
            slot = slot.fuse(Part.makeCylinder(.65,.9,V(0,y,-.45)))
        tab = add(label+'Terminal','c2c7cb',blade.cut(slot))
        tab.setExpression('Placement.Base.y','-Dims.BodyDepth - 1.6 mm')
        tab.setExpression('Placement.Base.z',z)
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    assert group.Shape.isValid()
    doc.saveAs(str(SWITCH))
    return group


def build():
    group = part()
    with ZipFile(FULL) as z:
        gui = {n:z.read(n) for n in z.namelist() if n.startswith(('GuiDocument','ShapeAppearance','thumbnails/'))}
    doc = App.openDocument(str(FULL))
    frame = doc.Chassis.LinkedObject.Document
    t = frame.Torso.LinkedObject.Document.Name+'#Params.'
    base = frame.Name+'#Torso.LinkPlacement.Base.'
    link = doc.getObject('PowerSwitch') or doc.addObject('App::Link','PowerSwitch')
    link.LinkedObject = group
    link.Label = group.Label
    for axis,expr in [('x',f'{base}x + {t}SwitchFront + {t}SwitchWidth / 2'),
                      ('y',f'{base}y + {t}ShellWidth'),
                      ('z',f'{base}z + {t}SwitchBottom + {t}SwitchHeight / 2')]:
        link.setExpression('LinkPlacement.Base.'+axis,expr)
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    print(link.Shape.BoundBox,link.LinkPlacement)
    doc.save()
    with ZipFile(FULL,'a',ZIP_DEFLATED) as z:
        for name,data in gui.items():
            if name not in z.namelist():
                z.writestr(name,data)


if __name__=='__main__':
    build()
