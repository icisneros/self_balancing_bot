"""Read-only installed switch verification for V1_Full or a relocated copy."""
from rocker import App, FULL, V, Part
from verify_electronics import clear
from pathlib import Path
from itertools import combinations
import sys


def check(file):
    doc = App.openDocument(str(file))
    doc.recompute()
    assert all(Path(d.FileName).resolve().is_relative_to(file.parents[1])
               for d in App.listDocuments().values())
    link = doc.PowerSwitch
    switch = link.LinkedObject.Document
    frame = doc.Chassis.LinkedObject.Document
    shell = frame.Torso.LinkedObject.Document
    package = doc.Electronics.LinkedObject.Document
    assert all(o.isValid() for d in App.listDocuments().values() for o in d.Objects)
    assert link.Visibility and link.LinkedObject.Visibility
    assert (link.LinkPlacement.Base - V(0,56.25,93)).Length < 1e-6
    assert switch.OffMark.Shape.BoundBox.ZMax < 0 < switch.OnMark.Shape.BoundBox.ZMin
    assert switch.OffMark.Shape.Volume > 0 and switch.OnMark.Shape.Volume > 0
    assert link.Shape.isValid() and len(link.Shape.Solids) == 14
    for a,b in combinations(link.Shape.Solids,2):
        clear(a,b)
    items = [o for r in (doc.Chassis,doc.LeftDrive,doc.RightDrive)
             for o in r.LinkedObject.Group] + [doc.Electronics,doc.Battery]
    for o in items:
        clear(link.Shape,o.Shape)
    assert link.Shape.distToShape(frame.Torso.Shape)[0]<1e-6
    d = shell.Params
    p = switch.Dims
    assert abs(d.SwitchWidth.Value - p.BodyWidth.Value - .054)<1e-6
    assert abs(p.ClipSpan.Value - d.SwitchHeight.Value - .05)<1e-6
    assert p.ClipShoulder.Value > d.Wall.Value
    # Whole +Z withdrawal with switch stationary. Sweep individual solid bounds.
    offset = doc.Electronics.LinkPlacement.Base
    for s in doc.Electronics.Shape.Solids:
        b = s.BoundBox
        corner = V(b.XMin,b.YMin,b.ZMin)
        sweep = Part.makeBox(b.XLength,b.YLength,b.ZLength+80,corner)
        clear(sweep,link.Shape)
    for obj in (package.Bluetooth, package.IMU, package.MotorShield, package.Backing):
        piece = obj.Shape.translated(offset)
        print(obj.Name,round(piece.distToShape(link.Shape)[0],4))
    print('Package clearance',link.Shape.distToShape(doc.Electronics.Shape)[0])
    for name in ('LowerTerminal','CenterTerminal'):
        blade = switch.getObject(name).Shape.translated(link.LinkPlacement.Base)
        print(name,blade.distToShape(doc.Electronics.Shape)[0])
    for delta in (.3,0):
        d.SwitchBottom = 27+delta
        shell.recompute()
        frame.recompute()
        doc.recompute()
        assert abs(link.LinkPlacement.Base.z-93-delta)<1e-6
        clear(frame.Torso.Shape,link.Shape)
    for width in (12.4,12.446):
        p.BodyWidth = width
        switch.recompute()
        doc.recompute()
        assert abs(switch.Housing.Shape.BoundBox.XLength-width)<1e-6
    print('Orientation, fit, withdrawal and parameter propagation passed')


if __name__=='__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else FULL)
