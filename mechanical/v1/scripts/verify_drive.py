"""Validate the saved V1 drivetrain in global coordinates, without changing files."""
from drivetrain import App, OUTPUT, V, Part
from itertools import combinations

doc=App.openDocument(str(OUTPUT))
doc.recompute()
chassis=doc.Frame.LinkedObject.Document
assert chassis.Layout.Separation.Value==doc.DriveLayout.HubOutset.Value==0
assert len(doc.Frame.Shape.Solids)==5
frame={o.Name:o.Shape.copy() for o in chassis.Chassis.Group}
drive={o.Name:o.Shape.copy() for g in (doc.LeftDrive,doc.RightDrive) for o in g.Group}
shapes={**frame,**drive}
assert len(shapes)==11 and all(s.isValid() and len(s.Solids)==1 for s in shapes.values())
boxes={n:s.optimalBoundingBox(False) for n,s in shapes.items()}
overlaps=[]
for a,b in combinations(shapes,2):
    if a in frame and b in frame:continue
    if not boxes[a].intersect(boxes[b]):continue
    print('Checking',a,b,flush=True)
    result=shapes[a].common(shapes[b])
    print('  ',result.isValid(),len(result.Solids),result.Volume)
    if result.Solids or not result.isValid():overlaps.append((a,b,result.Volume))
print('Overlaps',overlaps)
assert not overlaps
for side,sign in [('Left',1),('Right',-1)]:
    m,h,w,p=[shapes[side+k] for k in ['Motor','Hub','Wheel','Plate']]
    def cylinder(s,r,point,axis=V(0,1,0)):
        return any(isinstance(c,Part.Cylinder) and abs(c.Radius-r)<1e-5
                   and abs(c.Axis.dot(axis))>.999999 and (c.Center-point).cross(axis).Length<1e-5
                   for c in (f.Surface for f in s.Faces))
    for s,r in [(m,2),(h,2),(w,35),(p,6),(frame['Base'],13)]:
        assert cylinder(s,r,V())
    for direction in [-1,1]:
        for s,r in [(m,1.25),(p,1.75)]:
            assert cylinder(s,r,V(0,sign*65,direction*8.5))
        bolt=V(sign*direction*6.35/2**.5,sign*77.5,direction*6.35/2**.5)
        assert cylinder(h,1.1303,bolt) and cylinder(w,1.5494,bolt)
    assert cylinder(h,1.25,V(0,sign*75,0),V(0,0,1))
    assert any(isinstance(f.Surface,Part.Plane) and abs(f.CenterOfMass.z-1.5)<1e-6
               and abs(f.CenterOfMass.y-sign*73.5)<1e-5 and f.normalAt(0,0).z>.99999
               for f in m.Faces)
    for a,b,expected in [(m,p,0),(m,h,0),(h,w,0),(p,h,5),(m,w,.1)]:
        dist=a.distToShape(b)[0]
        print(side,'distance',dist,'expected',expected)
        assert abs(dist-expected)<1e-4
    print(side,'base to motor',frame['Base'].distToShape(m)[0])
print('Motor rear clearance',drive['LeftMotor'].distToShape(drive['RightMotor'])[0])
for side,sign in [('Left',1),('Right',-1)]:
    bb=boxes[side+'Wheel']
    assert abs(bb.Center.y-sign*81.35)<1e-4 and abs(bb.ZLength-70)<1e-4
    assert abs(boxes[side+'Hub'].Center.y-sign*75)<1e-4
    # Tire edges, unlike the outer boss, lie at +/-4 from the wheel center.
    tire=[f for f in drive[side+'Wheel'].Faces if isinstance(f.Surface,Part.Cylinder)
          and abs(f.Surface.Radius-35)<1e-5]
    assert all(abs(f.optimalBoundingBox(False).Center.y-sign*79.85)<1e-4 for f in tire)
for offset in [.5,0]:
    doc.DriveLayout.HubOutset=offset
    doc.recompute()
    for side,sign in [('Left',1),('Right',-1)]:
        for key in ('Hub','Wheel'):
            obj=doc.getObject(side+key)
            assert abs(obj.LinkPlacement.Base.y-sign*(77.5+offset))<1e-5
print('Track and hub movement passed')
