"""Authoritative Part Design bodies, assembly names and print orientations."""
import FreeCAD as App
import Part
from pathlib import Path
from tempfile import TemporaryDirectory

# File stem, assembly object, construction group/index, print rotation.
JOBS = [
    ('01_motor_tub', 'MotorTub', 'Base', 16, 'X', 0),
    ('02_left_motor_plate', 'LeftMotorPlate', 'Base', 7, 'X', 90),
    ('03_right_motor_plate', 'RightMotorPlate', 'Base', 6, 'X', -90),
    ('04_middle_frame', 'Spine', 'Spine', 0, 'Y', -90),
    ('05_middle_cover', 'Door', 'Door', 0, 'Y', 90),
    ('06_regulator_bridge', 'BuckBridge', 'BuckBridge', 0, 'Y', 90),
    ('07_rocker_keeper', 'RockerKeeper', 'Switch', 1, 'X', 90),
    ('08_bluetooth_bridge', 'RadioBridge', 'RadioBridge', 0, 'Y', 90),
    ('09_battery_crown', 'Crown', 'Crown', 0, 'Y', -90),
    ('10_battery_hatch', 'Hatch', 'Hatch', 0, 'Y', 90),
    ('11_motor_retainer', 'MotorRetainer', 'Base', 17, 'X', 0),
]


def load_bodies(directory):
    bodies = {}
    for stem, name, *_ in JOBS:
        path = (directory / (stem + '.FCStd')).resolve(strict=True)
        doc = App.openDocument(str(path))
        doc.recompute()
        body = doc.getObject(stem[3:].title().replace('_', ''))
        if (not body or body.TypeId != 'PartDesign::Body' or not body.Tip
                or body.Shape.isNull() or len(body.Shape.Solids) != 1
                or not body.Shape.isValid() or any('Invalid' in o.State for o in doc.Objects)):
            raise ValueError(f'Expected one valid solid in the original Body of {path}')
        bodies[name] = body
    return bodies


def save_links(out, bodies, components):
    """Save both entry points beside the parts directory so paths stay relative."""
    import assembly_tree
    for filename in ('assembly', 'printed_parts'):
        doc = App.newDocument()
        # FreeCAD requires a saved owner before assigning external links.
        # Stage beside baseline to preserve relative paths and discard its empty backup.
        stage = TemporaryDirectory(dir=out.parent)
        target = out / (filename + '.FCStd')
        doc.saveAs(str(Path(stage.name) / target.name))
        for name in (components if filename == 'assembly' else bodies):
            if name in bodies:
                body = bodies[name]
                obj = doc.addObject('App::Link', name if filename == 'assembly' else body.Name)
                obj.LinkedObject = body
                obj.LinkTransform = True
                obj.Label = body.Label
            else:
                seq = components[name]
                obj = doc.addObject('Part::Feature', name)
                obj.Shape = Part.makeCompound([s for s,c in seq]) if len(seq)>1 else seq[0][0]
                obj.addProperty('App::PropertyStringList','Palette').Palette = [c for s,c in seq]
        if filename == 'assembly':
            assembly_tree.organize(doc)
        doc.recompute()
        doc.save()
        saved = Path(doc.FileName)
        App.closeDocument(doc.Name)
        saved.replace(target)
        stage.cleanup()
