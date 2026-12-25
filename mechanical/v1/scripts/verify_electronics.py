"""Check the installed electronics and re-opened package. No files modified."""
from carrier import App, FULL
from battery import V, Part
from pathlib import Path
from itertools import combinations
from zipfile import ZipFile
from xml.etree import ElementTree as ET
import sys


def clear(a,b):
    if a.BoundBox.intersect(b.BoundBox):
        shared = a.common(b)
        assert shared.isValid() and not shared.Solids, (a.BoundBox,b.BoundBox,shared.Volume)


def check(path):
    full = App.openDocument(str(path))
    full.recompute()
    frame = full.Chassis.LinkedObject.Document
    doc = full.Electronics.LinkedObject.Document
    assert all(Path(d.FileName).resolve().is_relative_to(path.parents[1])
               for d in App.listDocuments().values())
    for d in App.listDocuments().values():
        assert all(o.isValid() for o in d.Objects), d.Name
    groups = [doc.Supports,doc.RedBoard,doc.MotorShield,doc.Adhesive,doc.IMU,doc.Bluetooth]
    roots = [full.Chassis,full.LeftDrive,full.RightDrive,full.Battery,full.Electronics]
    components = [o for r in roots[:3] for o in r.LinkedObject.Group] + [full.Battery]
    visible = roots + components + groups + [doc.Backing] + [o for g in groups for o in g.Group]
    for o in visible:
        assert o.Visibility, o.Name
        if o.TypeId == 'App::Link':
            assert o.LinkedObject.Visibility, o.Name
    for d in (full, frame, doc):
        with ZipFile(d.FileName) as z:
            gui = ET.fromstring(z.read('GuiDocument.xml'))
            for view in gui.find('ViewProviderData'):
                if view.get('name') in {o.Name for o in visible if o.Document == d}:
                    assert view.find("./Properties/Property[@name='Visibility']/Bool").get('value') == 'true'
    assert len(components)==12
    shape = full.Electronics.Shape
    assert shape.isValid() and len(shape.Solids)==1+sum(len(g.Shape.Solids) for g in groups)
    print('Installed solids',len(shape.Solids),'bounds',shape.BoundBox)
    for a,b in combinations(shape.Solids,2):
        clear(a,b)
    for o in components:
        clear(shape,o.Shape)
    # A conservative bounding prism for every solid except the backing.
    # The separate verify_carrier.py checks the three backing regions.
    for g in groups:
        for s in g.Shape.Solids:
            b = s.BoundBox
            corner = V(b.XMin,b.YMin,b.ZMin) + full.Electronics.LinkPlacement.Base
            assert corner.z+80 > 129.5
            travel = Part.makeBox(b.XLength,b.YLength,b.ZLength+80,corner)
            for o in components:
                if o.Name not in ('Cap','Battery'):
                    clear(travel,o.Shape)
    # USB opening and socket in the same body frame. Check straight access
    # through the wall over the socket's entire projected envelope.
    b = doc.UsbSocket.Shape.BoundBox
    origin = full.Electronics.LinkPlacement.Base + doc.RedBoard.Placement.Base
    c = origin + b.Center
    print('USB face center',V(c.x,origin.y+b.YMin,c.z))
    access = Part.makeBox(b.XLength,12,b.ZLength,V(origin.x+b.XMin,origin.y+b.YMin-12,origin.z+b.ZMin))
    clear(access,frame.Torso.Shape)
    clear(access,shape)
    assert abs(c.z-107.5)<.01 and abs(c.x+3.3)<.2
    assert abs(shape.BoundBox.XMax-14.6)<1e-5
    print('Shield wall gap',doc.MotorShield.Shape.translated(full.Electronics.LinkPlacement.Base).distToShape(frame.Torso.Shape)[0])
    assert abs(doc.RedBoard.Shape.distToShape(doc.MotorShield.Shape)[0])<1e-6
    for name in ['Supports','Adhesive']:
        assert doc.getObject(name).Shape.distToShape(doc.Backing.Shape)[0]<1e-6
    for g in (doc.IMU,doc.Bluetooth):
        assert g.Shape.distToShape(doc.Adhesive.Shape)[0]<1e-6
    for delta in (.3,0):
        if 'GlueLift' in doc.BoardLayout.PropertiesList:
            doc.BoardLayout.GlueLift=delta
        else:
            doc.BoardLayout.BoardStandoffHeight=5+delta
        doc.BoardLayout.IMUAcross=89+delta
        doc.BoardLayout.BluetoothDown=44+delta
        doc.recompute()
        full.recompute()
        assert abs(full.Electronics.Shape.BoundBox.XMax-14.6-delta)<1e-6
        assert abs(doc.Standoff.Shape.BoundBox.XMax-5-delta)<1e-6
        assert abs(doc.IMU.Placement.Base.y-89-delta)<1e-6
        assert abs(doc.Bluetooth.Placement.Base.z+44+delta)<1e-6
    print('Visibility, collisions, upward removal, USB access and parameter edits passed')


if __name__ == '__main__':
    check(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else FULL)
