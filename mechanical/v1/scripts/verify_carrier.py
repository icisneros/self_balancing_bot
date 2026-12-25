"""Read-only phase 4.3 checks, optionally against a relocated V1_Full.FCStd."""
from carrier import App, FULL
from battery import Part, V
from pathlib import Path
import sys


def clear(a, b):
    if a.BoundBox.intersect(b.BoundBox):
        common = a.common(b)
        assert common.isValid() and not common.Solids, common.Volume


def check(file):
    doc = App.openDocument(str(file))
    doc.recompute()
    assert all(Path(d.FileName).resolve().is_relative_to(file.parents[1])
               for d in App.listDocuments().values())
    frame = doc.Chassis.LinkedObject.Document
    torso = frame.Torso.LinkedObject.Document
    package = doc.Electronics.LinkedObject.Document
    foam = package.Backing.LinkedObject.Document
    assert frame.Layout.Separation.Value == 0

    def shape():
        for d in (foam, package, torso, frame, doc):
            d.recompute()
            assert all(o.isValid() for o in d.Objects), d.Name
        s = package.Backing.Shape.copy()
        s.Placement = doc.Electronics.LinkPlacement.multiply(s.Placement)
        assert s.isValid() and len(s.Solids) == 1
        return s

    s = shape()
    bb = s.BoundBox
    assert (bb.Center - V(-14, 0, 90.5)).Length < 1e-6
    assert abs(bb.ZMax - frame.Torso.Shape.BoundBox.ZMax) < 1e-6
    assert abs(s.Volume - (4*99*78 + 2*3*3.5*74.75)) < 1e-5
    installed = [item for group in (doc.Chassis, doc.LeftDrive, doc.RightDrive)
                 for item in group.LinkedObject.Group] + [doc.Battery]
    assert len(installed) == 12
    for item in installed:
        clear(s, item.Shape)
    # Continuous +Z sweep of the three rectangular regions until fully out.
    for block in (foam.Middle, foam.UsbEdge, foam.SwitchEdge):
        b = block.Shape.BoundBox
        corner = V(b.XMin, b.YMin, b.ZMin) + doc.Electronics.LinkPlacement.Base
        sweep = Part.makeBox(b.XLength, b.YLength, b.ZLength + 80, corner)
        assert corner.z + 80 > bb.ZMax
        for item in installed:
            if item.Name not in ('Cap', 'Battery'):
                clear(sweep, item.Shape)
    print('Flush carrier, 12 installed parts and lid-off extraction passed')
    # Same-wall pack, 4 mm compressed pads and 5 mm rim recess. Check the
    # alternative 3 mm center shift as well, without editing the battery.
    for x in (-2.5, -3):
        pack = Part.makeBox(20, 77, 33, V(x - 10, -38.5, 131.5))
        clear(pack, frame.Cap.Shape)
        clear(pack, s)
        assert abs(s.distToShape(pack)[0] - 2) < 1e-6
    print('Measured pack envelope clears carrier by 2 mm')
    for offset in (1, 0):
        doc.CarrierLayout.TopOffset = offset
        assert abs(shape().BoundBox.ZMax - 129.5 - offset) < 1e-6
    for delta in (2, 0):
        torso.Params.SeamHeight = 89 + delta
        assert abs(shape().BoundBox.ZMax - 129.5 - delta) < 1e-6
    for width in (104, 105):
        foam.Foam.CarrierWidth = width
        b = shape().BoundBox
        assert abs(b.YLength - width) < 1e-6 and abs(b.Center.y) < 1e-6
    foam.Foam.CornerRise = 0
    assert abs(shape().common(frame.Torso.Shape).Volume - 9.8) < 1e-5
    foam.Foam.CornerRise = 3.25
    clear(shape(), frame.Torso.Shape)
    print('Offset, seam, width, compressed corners and reset passed')


if __name__ == '__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else FULL)
