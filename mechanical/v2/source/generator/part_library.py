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
    """Save the assembly with relative links to the individual part files."""
    import assembly_tree
    # FreeCAD needs a saved owner before links can be assigned. Stage alongside
    # baseline so relative links stay valid and the initial backup stays temporary.
    target = out / 'assembly.FCStd'
    with TemporaryDirectory(dir=out.parent) as stage:
        saved = Path(stage) / target.name
        doc = App.newDocument()
        doc.saveAs(str(saved))
        for name, seq in components.items():
            if name in bodies:
                obj = doc.addObject('App::Link', name)
                obj.LinkedObject = bodies[name]
                obj.LinkTransform = True
            else:
                obj = doc.addObject('Part::Feature', name)
                obj.Shape = Part.makeCompound([s for s,c in seq]) if len(seq)>1 else seq[0][0]
                obj.addProperty('App::PropertyStringList','Palette').Palette = [c for s,c in seq]
        assembly_tree.organize(doc)
        doc.recompute()
        doc.save()
        App.closeDocument(doc.Name)
        saved.replace(target)
