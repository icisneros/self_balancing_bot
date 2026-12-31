"""Standalone packaging study. Run with FreeCAD Python. Rev 13 is read only."""
import FreeCAD as App
import Part

from pathlib import Path
root = Path(__file__).resolve().parents[1]
source = App.openDocument(str(root / 'assembly/B2_Service.FCStd'))
doc = App.newDocument('Holder')
parts = {}


def box(x, y, z, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, App.Vector(x, y, z))


def add(name, shape):
    assert shape.isValid() and shape.Volume > 0, name
    for other, solid in parts.items():
        overlap = shape.common(solid).Volume
        assert overlap < .001, (name, other, overlap)
    parts[name] = shape
    doc.addObject('Part::Feature', name).Shape = shape


# Increase the internal roof height locally for 38 mm tall packs and straps.
# Preserve the rib pattern, threading stations, seam and hatch.
crown = source.CrownFrame.Shape.cut(box(-19, -40, 185, 30, 80, 3))
for sign in (-1, 1):
    # Fixed end fences. Fit separate spacers for shorter bodies.
    crown = crown.fuse(box(-16, 39 if sign > 0 else -41, 153, 12, 2, 20))
assert len(crown.Solids) == 1
add('CrownStudy', crown.removeSplitter())
add('Hatch', source.BatteryFace.Shape)
add('PackLimit', box(-14.5, -38.5, 147.5, 20, 77, 38))
for name, y in [('LeftBand', -10), ('RightBand', 10)]:
    outer = box(-18.5, y-6, 146.5, 25, 12, 40)
    inner = box(-17.5, y-6, 147.5, 23, 12, 38)
    add(name, outer.cut(inner).fuse(box(6.5, y-6, 151, 1, 12, 26)))
add('PCMReserve', box(-16, -52, 146, 24, 10, 40))
# Continuous swept volume of a bare pack sliding out along +X.
# Both straps are undone and parked clear, hatch removed.
sweep = box(-14.5, -38.5, 147.5, 60, 77, 38)
for key in ('CrownStudy', 'PCMReserve'):
    assert sweep.common(parts[key]).Volume < .001, key
doc.recompute()
out = root / 'analysis/BatteryStudy.FCStd'
doc.saveAs(str(out))
App.closeDocument(doc.Name)
check = App.openDocument(str(out))
for name, shape in parts.items():
    assert abs(check.getObject(name).Shape.Volume - shape.Volume) < .001
print('Reopened', out, len(parts), 'checked shapes')
