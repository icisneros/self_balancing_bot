"""Phase 4.3. Add the installed foam envelope to the existing full assembly."""
from battery import App, ROOT, FULL
from zipfile import ZipFile, ZIP_DEFLATED

FOAM = ROOT / 'parts/ElectronicsCarrier.FCStd'
PACKAGE = ROOT / 'assembly/V1_Electronics.FCStd'


def length(obj, key, value, group, tip='', signed=False):
    obj.addProperty('App::PropertyDistance' if signed else 'App::PropertyLength',
                    key, group, tip)
    setattr(obj, key, value)


def carrier():
    doc = App.newDocument('ElectronicsCarrier')
    p = doc.addObject('App::VarSet', 'Foam')
    for key, value in [('CarrierWidth', 105), ('CarrierHeight', 78),
                       ('CarrierThickness', 4), ('EdgeThickness', 3.5)]:
        length(p, key, value, 'Measured')
    length(p, 'EdgeCompressionWidth', 3, 'Approximation', 'Width of each thinned strip')
    length(p, 'CornerRise', 3.25, 'Approximation', 'Equivalent installed compression at lower corners')
    # Origin at upper USB-side corner on the full-thickness component plane.
    # The side strips are centered through the foam thickness.
    def block(name, x, y, depth, width, height):
        b = doc.addObject('Part::Box', name)
        for prop, expr in [('Length', depth), ('Width', width), ('Height', height),
                           ('Placement.Base.x', x), ('Placement.Base.y', y),
                           ('Placement.Base.z', '-Height')]:
            b.setExpression(prop, expr)
        b.Visibility = False
        return b

    core = block('Middle', '-Foam.CarrierThickness', 'Foam.EdgeCompressionWidth',
                 'Foam.CarrierThickness', 'Foam.CarrierWidth - 2 * Foam.EdgeCompressionWidth',
                 'Foam.CarrierHeight')
    edges = [block(name, '-(Foam.CarrierThickness + Foam.EdgeThickness) / 2', y,
                   'Foam.EdgeThickness', 'Foam.EdgeCompressionWidth',
                   'Foam.CarrierHeight - Foam.CornerRise')
             for name, y in [('UsbEdge', '0 mm'), ('SwitchEdge', 'Foam.CarrierWidth - Foam.EdgeCompressionWidth')]]
    body = doc.addObject('Part::MultiFuse', 'Carrier')
    body.Label = 'Foam carrier | compressed edges'
    body.Shapes = [core] + edges
    body.Refine = True
    doc.recompute()
    assert body.Shape.isValid() and len(body.Shape.Solids) == 1
    doc.saveAs(str(FOAM))
    return body


def package(body):
    doc = App.newDocument('V1_Electronics')
    doc.saveAs(str(PACKAGE))
    group = doc.addObject('App::Part', 'Electronics')
    group.Label = 'Electronics package | V1'
    link = doc.addObject('App::Link', 'Backing')
    link.LinkedObject = body
    group.addObject(link)
    p = doc.addObject('App::VarSet', 'BoardLayout')
    group.addObject(p)
    length(p, 'BoardStandoffHeight', 5, 'Mounting', 'Foam face to RedBoard underside including glue')
    for name, u, v in [('Shield', 37, 40), ('IMU', 89, 11), ('Bluetooth', 90, 44)]:
        length(p, name + 'Across', u, 'Approximate centers', 'From USB edge toward switch (+Y)')
        length(p, name + 'Down', v, 'Approximate centers', 'From TOP downward (-Z)')
    doc.recompute()
    doc.save()
    return group


def build():
    body = carrier()
    group = package(body)
    # Preserve the prior assembly's camera and link appearances on headless save.
    with ZipFile(FULL) as source:
        gui = {n: source.read(n) for n in source.namelist()
               if n.startswith(('GuiDocument.xml', 'ShapeAppearance', 'thumbnails/'))}
    doc = App.openDocument(str(FULL))
    frame = doc.Chassis.LinkedObject.Document
    torso = frame.Torso.LinkedObject.Document
    link = doc.getObject('Electronics') or doc.addObject('App::Link', 'Electronics')
    link.LinkedObject = group
    link.Label = group.Label
    if not doc.getObject('CarrierLayout'):
        p = doc.addObject('App::VarSet', 'CarrierLayout')
        length(p, 'TopOffset', 0, 'Seating', 'Positive raises the carrier above the torso lip', True)
    t = torso.Name + '#Params.'
    base = frame.Name + '#Torso.LinkPlacement.Base.'
    for axis, expr in [('x', f'{base}x + {t}GuideFront'),
                       ('y', f'-{body.Document.Name}#Foam.CarrierWidth / 2'),
                       ('z', f'{base}z + {t}SeamHeight - 19 mm + {t}UpperLip + CarrierLayout.TopOffset')]:
        link.setExpression('LinkPlacement.Base.' + axis, expr)
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    print('Carrier', link.Shape.BoundBox)
    doc.save()
    with ZipFile(FULL, 'a', ZIP_DEFLATED) as out:
        for name, data in gui.items():
            if name not in out.namelist():
                out.writestr(name, data)


def archive():
    files = ['V1_Full', 'V1_Chassis', 'V1_Drivetrain', 'V1_Electronics']
    parts = ['Bottom', 'MotorMount', 'Top', 'Torso', 'Turnigy1000',
             'V1Hub', 'V1Motor', 'V1Wheel', 'ElectronicsCarrier']
    with ZipFile(FULL) as full:
        if b'V1_Fasteners.FCStd' in full.read('Document.xml'):
            files.extend(['V1_Fasteners','V1_FastenersAsFound','V1_Wiring'])
        if b'ZupayipaRocker.FCStd' in full.read('Document.xml'):
            parts.append('ZupayipaRocker')
        if b'TurnigyHarness.FCStd' in full.read('Document.xml'):
            parts.append('TurnigyHarness')
    with ZipFile(ROOT / 'V1_Full.zip', 'w', ZIP_DEFLATED) as z:
        for folder, names in [('assembly', files), ('parts', parts)]:
            for name in names:
                path = ROOT / folder / (name + '.FCStd')
                z.write(path, path.relative_to(ROOT))
        for name in ['V1_Battery.png', 'V1_Carrier.png', 'V1_Electronics.png', 'V1_Rocker.png', 'V1_Installation.png']:
            path = ROOT / 'assembly' / name
            if path.exists():
                z.write(path, path.relative_to(ROOT))


if __name__ == '__main__':
    build()
    archive()
