"""Probe candidate rigid foam-board envelopes against the saved V1 torso, in mm."""
import FreeCAD as App
import Part
from pathlib import Path


def check():
    file = Path(__file__).resolve().parents[1] / 'assembly/V1_Chassis.FCStd'
    doc = App.openDocument(str(file))
    doc.recompute()
    assert doc.Layout.Separation.Value == 0
    torso = doc.Torso.Shape
    params = doc.Torso.LinkedObject.Document.Params
    top = torso.BoundBox.ZMax
    guide = params.GuideFront.Value - params.ShellDepth.Value / 2
    width = 105.0
    # Registered against the guide, centered laterally, top flush with the lip.
    for height, thickness in [(75, 4), (78, 4), (75, 4.5), (78, 4.5)]:
        origin = App.Vector(guide - thickness, -width / 2, top - height)
        board = Part.makeBox(thickness, width, height, origin)
        overlap = torso.common(board)
        assert overlap.isValid()
        print(f'{width:g} x {height} x {thickness:g} mm, overlap {overlap.Volume:.3f} mm^3')
        if thickness == 4:
            assert abs(overlap.Volume - (0 if height == 75 else 11.2)) < 1e-5
        else:
            assert overlap.Volume > 0


    # Sensitivity study only. Assume a 3 mm strip on each side with
    # compression split equally across the two faces. No corner trimming.
    for rise in (0, 3):
        bottom = top + rise - 78
        board = Part.makeBox(4, 99, 78, App.Vector(guide - 4, -49.5, bottom))
        for y in (-52.5, 49.5):
            strip = Part.makeBox(3.5, 3, 78, App.Vector(guide - 3.75, y, bottom))
            board = board.fuse(strip)
        intrusion = torso.common(board).Volume
        print(f'Rise {rise} mm, torso overlap {intrusion:.3f} mm^3')
        assert abs(intrusion - (0 if rise else 9.8)) < 1e-5
        assert doc.Cap.Shape.common(board).Volume < 1e-5
        # 5 mm recess from the cap rim. Check both possible wall choices.
        for offset in (-3, 3):
            pack = Part.makeBox(20, 77, 33, App.Vector(offset - 10, -38.5, 126.5 + 5))
            assert doc.Cap.Shape.common(pack).Volume < 1e-5
            volume = pack.common(board).Volume
            print(f'  Pack X {offset:+} mm, carrier overlap {volume:.3f} mm^3')
            assert abs(volume - (77 if rise and offset < 0 else 0)) < 1e-5


if __name__ == '__main__':
    check()
