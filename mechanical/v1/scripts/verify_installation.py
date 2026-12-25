"""Read-only phase 4.9 fit audit. Report expected nut clashes explicitly."""
from installation import App, FULL, V, Part
from verify_electronics import clear
from itertools import combinations
from pathlib import Path
import sys


def check(path):
    d = App.openDocument(str(path))
    d.recompute()
    h = d.Fasteners.LinkedObject.Document
    w = d.WireSpace.LinkedObject.Document
    alt = App.openDocument(str(path.with_name('V1_FastenersAsFound.FCStd')))
    assert len(alt.Hardware.Shape.Solids)==39 and not alt.getObject('LeftPlateRearNut')
    for doc in App.listDocuments().values():
        assert Path(doc.FileName).resolve().is_relative_to(path.parents[1])
        assert all(o.isValid() for o in doc.Objects)
    frame = d.Chassis.LinkedObject.Document
    base = frame.Base.Shape
    assert frame.Layout.Separation.Value == 0
    pieces = [o for g in (d.Chassis,d.LeftDrive,d.RightDrive) for o in g.LinkedObject.Group]
    pieces += [d.Electronics,d.PowerSwitch,d.Battery,d.UsbSidePad,d.SwitchSidePad,d.BatteryHarness]
    gear = [o for o in h.Hardware.Group if hasattr(o,'Finish')]
    wire = [o for group in w.Clearance.Group for o in group.Group]
    assert len(gear)==40 and len(wire)==21
    assert all(o.Visibility and o.Shape.isValid() for o in gear+wire+[d.Fasteners,d.WireSpace])
    for a,b in combinations(gear+wire,2):
        try:
            clear(a.Shape,b.Shape)
        except AssertionError:
            print('Internal conflict',a.Name,b.Name,flush=True)
            raise
    conflicts = {}
    for a in gear+wire:
        for b in pieces:
            if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):
                continue
            hit = a.Shape.common(b.Shape)
            assert hit.isValid()
            if hit.Solids:
                print('OVERLAP',a.Name,b.Name,round(hit.Volume,5),flush=True)
                assert b.Name=='Base' and 'Plate' in a.Name and a.Name.endswith('Nut')
                conflicts[a.Name]=hit.Volume
    assert len(conflicts)==4 and 6<conflicts['LeftPlateRearNut']<6.2
    assert sum(.50<v<.55 for v in conflicts.values())==3
    print('No other overlaps with fasteners or wiring reservations',flush=True)
    for side,sign in [('Left',1),('Right',-1)]:
        hub = d.getObject(side+'Drive').LinkedObject.Document.getObject(side+'Hub')
        head = h.getObject(side+'MotorHighHead')
        gap = head.Shape.distToShape(hub.Shape)[0]
        print(side,'head to hub',gap)
        assert gap > 3
        for level in ('High','Low'):
            tip = h.getObject(side+'Motor'+level+'Tip')
            depth = 65 - min(abs(tip.Shape.BoundBox.YMin),abs(tip.Shape.BoundBox.YMax))
            assert abs(depth-5.5)<1e-6 and depth<=6
    # Recompute native screw lengths so all four nominal kit sizes can be compared.
    for n in (12,16,20,8):
        h.Lengths.Gearbox=n
        h.Lengths.EndPlate=n
        h.Lengths.LowerJoint=n
        h.Lengths.UpperJoint=n
        h.recompute()
        d.recompute()
        assert abs(h.LeftMotorHighTip.Shape.BoundBox.YMin-(67.5-n))<1e-6
        assert abs(h.LeftPlateFrontShank.Shape.BoundBox.YMin-(67.5-n))<1e-6
        assert abs(d.Fasteners.Shape.Volume-h.Hardware.Shape.Volume)<1e-5
        print('M3 x',n,'gearbox insertion',n-2.5,'nut projection',round(n-7.4,1),flush=True)
        for side in ('Left','Right'):
            lower = h.getObject(side+'LowerJointShank').Shape
            overlap = lower.common(base).Volume
            print(side,'lower joint vs base',round(overlap,5),flush=True)
            assert (overlap>1e-6) == (n>=16)
            for end in ('Front','Rear'):
                clear(h.getObject(side+'Plate'+end+'Shank').Shape,base)
            clear(h.getObject(side+'UpperJointShank').Shape,frame.Torso.Shape)
    for key in ('EndPlate','LowerJoint','UpperJoint'):
        setattr(h.Lengths,key,12)
    h.recompute()
    d.recompute()
    print('Length comparisons complete. Four nut clashes remain in the complete set.')


if __name__=='__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else FULL)
