"""Read-only V1 service checks at the installed datums. Units mm."""
from verify_full import App, Part, V, ROOT, Path, sys
from verify_electronics import clear


def hit(a,b):
    if not a.BoundBox.intersect(b.BoundBox):
        return False
    shared=a.common(b)
    assert shared.isValid()
    return bool(shared.Solids)


def check(path):
    doc=App.openDocument(str(path))
    doc.recompute()
    frame=doc.Chassis.LinkedObject.Document
    assert frame.Layout.Separation.Value==doc.CarrierLayout.TopOffset.Value==0
    static=[o for o in doc.Objects if hasattr(o,'Shape') and o.Name not in ('LeftDrive','RightDrive')]
    # Rotation around Y preserves every point's axial coordinate. Compare
    # against the entire stationary assembly, including hardware and wiring.
    half=max(max(abs(b.YMin),abs(b.YMax)) for b in
             (o.Shape.optimalBoundingBox(False) for o in static))
    for side,k in [('Left',1),('Right',-1)]:
        drive=doc.getObject(side+'Drive').LinkedObject.Document
        motor,hub,wheel=[drive.getObject(side+key).Shape for key in ('Motor','Hub','Wheel')]
        def near(shape):
            b=shape.optimalBoundingBox(False)
            return min(abs(b.YMin),abs(b.YMax))
        print(side,'stationary half-span',half,'hub margin',near(hub)-half,
              'wheel margin',near(wheel)-half,flush=True)
        assert near(hub)>half and near(wheel)>half
        # Only the D-shaft rotates with the hub beyond the face boss.
        outboard=Part.makeBox(40,20,40,V(-20,67.5 if k==1 else -87.5,-20))
        extension=motor.common(outboard)
        assert extension.Solids and extension.isValid()
        shaft=Part.makeCylinder(2.00001,14,V(0,k*67.5,0),V(0,k,0))
        assert not extension.cut(shaft).Solids
        for o in static:
            clear(shaft,o.Shape)
        # A 2 mm across-flats hex bit fits inside this circumscribing probe.
        # Check normal approach past the mounted wheel and hub.
        for x,z in [(0,8.5),(0,-8.5),(10.6,12.2),(-10.6,12.2)]:
            rod=Part.makeCylinder(2/3**.5,28,V(x,k*69.2,z),V(0,k,0))
            blocked=[n for n,s in [('hub',hub),('wheel',wheel)] if hit(rod,s)]
            print(side,'driver',x,z,blocked,flush=True)
            if not x:
                assert 'hub' in blocked
        # Illustrative socket outside diameter, open underside required.
        for label,z in [('lower',35),('upper',124)]:
            tool=Part.makeCylinder(4,10,V(0,k*60.75,z),V(0,0,-1))
            print(side,label,'8 mm socket conflicts',
                  [o.Name for o in frame.Chassis.Group if hit(tool,o.Shape)],flush=True)
        for x in [-10.6,10.6]:
            tool=Part.makeCylinder(4,10,V(x,k*62.5,12.2),V(0,-k,0))
            print(side,x,'8 mm socket conflicts',
                  [n for n,s in [('base',frame.Base.Shape),('motor',motor)] if hit(tool,s)],flush=True)
    # Cap lift after disconnecting power and removing both upper bolts.
    # In the moving cap frame all material at or above the rim goes down.
    # The lip and carrier fit inside this constant outer profile for 3 mm.
    lip=frame.Torso.Shape
    cap=frame.Cap.Shape
    rim=cap.optimalBoundingBox(False).ZMin
    assert abs(rim-126.5)<1e-5
    outer=max(lip.slice(V(0,0,1),128),key=lambda w:w.Length)
    assert outer.isClosed()
    profile=Part.Face(outer).extrude(V(0,0,3)).translated(V(0,0,rim-128))
    for s in [cap,doc.Battery.Shape,doc.UsbSidePad.Shape,doc.SwitchSidePad.Shape,doc.BatteryHarness.Shape]:
        clear(profile,s)
    clip=Part.makeBox(160,160,10,V(-80,-80,rim))
    for s in (lip,doc.Electronics.Shape):
        high=s.common(clip)
        assert high.isValid() and high.Solids and not high.cut(profile).Solids
    print('Cap clears full lip and electronics above rim during vertical separation')
    # Complement the carrier, electronics and switch sweep checks with all
    # remaining fasteners. Flexible leads are disconnected and moved aside.
    bolts=doc.Fasteners.LinkedObject.Document.Hardware.Group
    blocks=[o.Shape.BoundBox for o in bolts if hasattr(o,'Shape') and 'UpperJoint' not in o.Name]
    for solid in doc.Electronics.Shape.Solids:
        b=solid.optimalBoundingBox(False)
        b.add(V(b.XMax,b.YMax,b.ZMax+80))
        assert not any(b.intersect(block) for block in blocks)
    print('Carrier travel clear of remaining hardware')


if __name__=='__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else ROOT/'assembly/V1_Full.FCStd')
