"""Read-only fit and propagation tests. Optional argument is a relocated assembly."""
from battery import App, V, Part, FULL
from pathlib import Path
import sys

def check(file):
    doc=App.openDocument(str(file))
    doc.recompute()
    assert all(Path(d.FileName).resolve().is_relative_to(file.parents[1]) for d in App.listDocuments().values())
    assert all(o.isValid() for o in doc.Objects)
    frame=doc.Chassis.LinkedObject.Document
    pack=doc.Battery.LinkedObject.Document
    assert pack.Pack.Connections.startswith('XT60 discharge')
    assert abs(pack.Pack.PackMass.getValueAs('kg').Value-.087)<1e-7
    assert frame.Layout.Separation.Value==0
    components={o.Name:o.Shape for group in (doc.Chassis,doc.LeftDrive,doc.RightDrive)
                for o in group.LinkedObject.Group}
    assert len(components)==11 and sum(len(o.Shape.Solids) for o in
        [doc.Chassis,doc.LeftDrive,doc.RightDrive,doc.Battery])==12
    if doc.getObject('BatteryHarness'):
        from verify_power import installed
        return installed(doc, frame, pack, components)
    def inspect():
        doc.recompute()
        s=doc.Battery.Shape
        assert s.isValid() and len(s.Solids)==1
        envelope=pack.Envelope.Shape.copy()
        envelope.translate(doc.Battery.LinkPlacement.Base)
        b=envelope.optimalBoundingBox(False)
        cap=frame.Cap.Shape
        assert abs(envelope.distToShape(cap)[0]-1)<1e-5
        assert (s.Solids[0].CenterOfMass-b.Center).Length<1e-5
        assert not envelope.common(cap).Solids
        return envelope
    box=inspect()
    bb=box.optimalBoundingBox(False)
    print('Pack envelope',bb,'center',box.CenterOfMass)
    for name,item in components.items():
        if bb.intersect(item.optimalBoundingBox(False)):
            common=box.common(item)
            assert common.isValid() and not common.Solids,name
    print('No interference with 11 installed components')
    # Entire straight insertion path through the open underside of the separate cover.
    swept=Part.makeBox(20,77,bb.ZMax-125,V(-10,-38.5,125))
    shared=swept.common(frame.Cap.Shape)
    assert shared.isValid() and not shared.Solids
    print('Straight insertion into removed cover clear')
    torso=frame.Torso.LinkedObject.Document
    for delta in (4,0):
        torso.Params.SeamHeight=89+delta
        torso.recompute()
        frame.recompute()
        assert abs(inspect().CenterOfMass.z-box.CenterOfMass.z-delta)<1e-5
    for length in (79,77):
        pack.Pack.PackLength=length
        pack.recompute()
        assert abs(inspect().CenterOfMass.z-box.CenterOfMass.z+.36*(length-77))<1e-5
    for drop in (5,0):
        doc.BatteryLayout.LowerBy=drop
        doc.recompute()
        assert abs(doc.Battery.Shape.Solids[0].CenterOfMass.z-box.CenterOfMass.z+drop)<1e-5
    print('Torso, pack length and vertical adjustment passed')
if __name__=='__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else FULL)
