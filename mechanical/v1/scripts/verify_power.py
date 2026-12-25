"""Phase 4.8 read-only checks called by verify_battery.py."""
from itertools import combinations
from battery import Part, V
from verify_electronics import clear


def installed(doc, frame, pack, components):
    battery = doc.Battery
    harness = doc.BatteryHarness
    cap = frame.Cap.Shape
    pads = [doc.UsbSidePad,doc.SwitchSidePad]
    e = doc.Electronics.LinkedObject.Document
    assert all(obj.Visibility for obj in [battery,harness,*pads])
    assert (battery.LinkPlacement.Base - V(-2.5,0,148)).Length < 1e-6
    assert (battery.Shape.Solids[0].CenterOfMass - V(-2.5,0,148)).Length < 1e-6
    assert (harness.LinkPlacement.Base - battery.LinkPlacement.Base).Length < 1e-6
    envelope = pack.Envelope.Shape.translated(battery.LinkPlacement.Base)
    assert abs(envelope.BoundBox.ZMin - frame.Cap.LinkPlacement.Base.z - 5)<1e-6
    assert abs(envelope.distToShape(cap)[0] - 4)<1e-6
    assert abs(envelope.distToShape(doc.Electronics.Shape)[0] - 2)<1e-6
    assert abs(harness.Shape.distToShape(cap)[0] - .4)<1e-6
    for pad in pads:
        for face in (battery.Shape,cap):
            assert pad.Shape.distToShape(face)[0]<1e-6
        assert abs(pad.Shape.Volume - 4*18*20)<1e-6
    static = list(components.values())+[doc.Electronics.Shape,doc.PowerSwitch.Shape]
    power = [envelope,harness.Shape]+[p.Shape for p in pads]
    for a,b in combinations(power,2):
        clear(a,b)
    for a,b in combinations(harness.Shape.Solids,2):
        clear(a,b)
    for a in power:
        assert a.isValid()
        for b in static:
            clear(a,b)
    print('Battery, pad contacts, harness, chassis, switch and electronics passed')
    # A bare pack can slide axially through the removed cap. Attached pads
    # and cable disengagement are separate physical operations.
    sweep = Part.makeBox(20,77,40,V(-12.5,-38.5,124.5))
    clear(sweep,cap)
    # Opening the lid translates all power components away from the electronics.
    for a in power:
        assert a.BoundBox.ZMin > doc.Electronics.Shape.BoundBox.ZMax
    for key in ('MaleStud','RetainingNut','Standoff'):
        objects = [o for o in e.Supports.Group if o.Name.startswith(key)]
        assert len(objects)==4
        for obj in objects:
            b = obj.Shape.BoundBox
            assert abs(b.XLength - (2 if key=='RetainingNut' else 5))<1e-6
            if key=='MaleStud':
                assert abs(b.YLength-2.5)<1e-6 and abs(b.XMin-5)<1e-6
    gap = min(n.Shape.distToShape(h.Shape)[0] for n in e.Supports.Group
              if n.Name.startswith('RetainingNut') for h in e.RedBoard.Group
              if h.Name.startswith('MatedHeader'))
    print('Minimum modeled nut to header gap',gap)
    assert gap>0
    torso = frame.Torso.LinkedObject.Document
    for delta in (2,0):
        torso.Params.SeamHeight=89+delta
        torso.recompute()
        frame.recompute()
        doc.recompute()
        assert abs(battery.LinkPlacement.Base.z-148-delta)<1e-6
        assert abs(harness.LinkPlacement.Base.z-148-delta)<1e-6
    for shift in (.1,0):
        doc.BatteryLayout.PadGap = 4+shift
        doc.BatteryLayout.RimRecess = 5+shift
        doc.recompute()
        assert (battery.LinkPlacement.Base-V(-2.5+shift,0,148+shift)).Length < 1e-6
        assert (battery.LinkPlacement.Base-harness.LinkPlacement.Base).Length < 1e-6
        for pad in pads:
            assert pad.Shape.distToShape(battery.Shape)[0]<1e-6
    print('Bare insertion, mounts, seam, pad and recess edits passed')
