"""Refresh the shared hardware library explicitly from a verified reconstruction."""
import FreeCAD as App
from pathlib import Path
import json, zipfile, sys

root = Path(__file__).resolve().parents[1]
doc = App.openDocument(str(root/'assembly/V1_Full.FCStd'))
items = {}
for side in ('Left', 'Right'):
    drive = doc.getObject(side+'Drive').LinkedObject.Document
    for part in ('Wheel','Motor','Hub'):
        items[side+part] = drive.getObject(side+part).Shape
for name in ('PowerSwitch','Battery','BatteryHarness'):
    items[name] = doc.getObject(name).Shape
for name in ('Supports','RedBoard','MotorShield','IMU','Bluetooth'):
    items[name] = doc.Electronics.LinkedObject.Document.getObject(name).Shape
for o in doc.Fasteners.LinkedObject.Document.Objects:
    if o.Name.startswith(('LeftMotor','RightMotor','LeftPlate','RightPlate')):
        items[o.Name] = o.Shape

target = Path(sys.argv[1])
origins = {}
with zipfile.ZipFile(target, 'w', zipfile.ZIP_DEFLATED) as z:
    for name, original in items.items():
        shape = original.copy()
        center = shape.optimalBoundingBox().Center
        origins[name] = list(center)
        shape.translate(-center)
        z.writestr(name+'.brep', shape.exportBrepToString())
target.with_suffix('.json').write_text(json.dumps(origins,indent=2)+'\n')
