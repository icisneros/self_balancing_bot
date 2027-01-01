"""Feet-off FRDM packaging trial in the B2 Rev 13 coordinate system, mm."""
import FreeCAD as A, Part
from frdm_stack import box, V, out, KX, KT
from itertools import combinations
import json

# Side wall inner/outer Y=-55/-68. Board datum is its lower left underside.
ORG = V(-14,29.05,128)
rot = A.Rotation(V(0,-1,0),V(0,0,-1),V(1,0,0),'ZXY')
pose = A.Placement(ORG,rot)
src = A.openDocument(str(out.parent/'assembly/B2_Service.FCStd'))
stk = A.openDocument(str(out/'FRDM_Stack.FCStd'))
old = A.openDocument(str(out/'FRDM_Fit.FCStd'))
doc = A.newDocument('RearMount')
parts = {}


def at(s):
    obj=s.copy()
    obj.Placement=pose.multiply(obj.Placement)
    return obj


def add(name,s,color):
    obj=doc.addObject('Part::Feature',name)
    obj.Shape=s
    obj.addProperty('App::PropertyString','Tint','Study').Tint=color
    parts[name]=s
    return s


def rod(y,z,r,start,length):
    return Part.makeCylinder(r,length,V(start,y,z),V(1,0,0))


# Remove obsolete tray locators and bosses inside the rear wall.
frame=src.Frame.Shape.cut(box(-19,-53,52,9,106,89))
# Close only the old USB aperture, preserve the curved outer rear corner.
frame=frame.fuse(box(-11,-68,108,16,13,16)).removeSplitter()
# The new access window is centered on J26, with a shoulder clearance allowance.
mouth=pose.multVec(V(84.5,11.3,KT+1.55))
frame=frame.cut(box(mouth.x-5.5,-70,mouth.z-7.5,11,17,15))
# Blind relief for RJ45, plus a channel for a 10 mm angled power plug.
frame=frame.cut(box(-13.5,-66.5,91.5,16,13,19.5))
frame=frame.cut(box(-15,-66.5,78.5,9,13,15))
# Return the power lead inboard below the plug.
frame=frame.cut(box(-15,-64,67,9,11,13))
# Close prior carrier bolt holes. Retain the unmodified outside surface.
for y,z in [(-35,61),(14,61),(-10,135.5)]:
    frame=frame.fuse(rod(y,z,2,-22,3))
stand=[]
for x in (12.7,67.3):
    for y in (3.55,49.79):
        pt=pose.multVec(V(x,y,0))
        frame=frame.cut(rod(pt.y,pt.z,1.45,-23,5))
        stand.append(rod(pt.y,pt.z,2.75,-19,5).cut(rod(pt.y,pt.z,1.45,-20,7)))
add('RearFrame',frame.removeSplitter(),'497087')
add('Spacers',Part.makeCompound(stand),'e7b85e')
base=add('K64F',at(Part.makeCompound([o.Shape for o in stk.K64F.Group if o.Name!='Feet'])),'276696')
sensor=add('AGM01',at(Part.makeCompound([o.Shape for o in stk.AGM01.Group])),'ef8437')
shift=ORG-V(-9,44,128)
for obj,key,color in [(old.RightAngleEnvelopes,'Adapters','c24b77'),(old.InternalUSB,'PowerPlug','31aaa0')]:
    s=obj.Shape.copy()
    s.translate(shift)
    add(key,s,color)
add('Cover',src.SeatedCover.Shape,'88adbf')
add('Switch',src.Rocker.Shape,'4a555c')
# Full swept volume of cable overmold and external lead along -Y, metal tip excluded.
add('FlashSweep',box(mouth.x-4,-104,mouth.z-6,8,mouth.y+104,12),'26a4a2')
# A small side carrier studies the space remaining beside the rocker.
# Mechanical retention, fastening and radio wiring remain to be designed.
add('RadioPlate',box(-19,31,62,3,22,39),'d7ad59')
radio=src.Bluetooth.Shape.copy()
radio.translate(V(-4.5,9.5,0))
add('Radio',radio,'3479a5')
doc.recompute()
assert len(frame.Solids)==1
for n,s in parts.items():
    assert s.isValid(),n
for (n,s),(m,t) in combinations(parts.items(),2):
    if s.BoundBox.intersect(t.BoundBox):
        assert s.common(t).Volume<.001,(n,m,s.common(t).Volume)
for o in src.Objects:
    if not hasattr(o,'Tint') or o.Module in ('Carrier','Routing','TrayClamps') or o.Name in ('Frame','SeatedCover','Rocker'):continue
    for k,s in parts.items():
        if k in ('RearFrame','Switch','Cover') or not s.BoundBox.intersect(o.Shape.BoundBox):continue
        assert s.common(o.Shape).Volume<.001,(k,o.Name)
# Install without the cover, radio plate or flash cable. Move rearward,
# slide toward the access wall, seat the board on the panel.
moving=Part.makeCompound([parts[n] for n in ('K64F','AGM01','Adapters','PowerPlug','Spacers')])
path=[(i+.5,12) for i in range(40,-1,-2)]+[(.5,i/2) for i in range(23,-1,-1)]+[(0,0)]
obstacles=Part.makeCompound([frame,src.Rocker.Shape,src.CrownFrame.Shape])
for dx,dy in path:
    test=moving.copy()
    test.translate(V(dx,dy,0))
    # Check only bodies overlapping a wall, avoiding expensive compound intersections.
    for bit in test.Solids:
        b=bit.BoundBox
        if b.YMin>-55 and b.YMax<43 and b.XMin>=-19 and b.ZMax<142:continue
        assert bit.common(obstacles).Volume<.001,(dx,dy,b)
report=dict(origin_mm=list(ORG),pcb_wall_gap_mm=55+ORG.y-KX,
            J26_recess_mm=68+mouth.y,J26_center_mm=list(mouth),sampled_positions=len(path),
            gaps_mm={key:round(parts[key].distToShape(parts[ref])[0],3) for key,ref in
                     [('Adapters','Cover'),('PowerPlug','RearFrame'),('FlashSweep','RearFrame'),
                      ('K64F','RearFrame'),('Radio','Switch')]})
print(report)
path=out/'FRDM_Rear.FCStd'
doc.saveAs(str(path))
A.closeDocument(doc.Name)
saved=A.openDocument(str(path))
for key,s in parts.items():
    assert abs(saved.getObject(key).Shape.Volume-s.Volume)<.001
(out/'FRDM_rear_checks.json').write_text(json.dumps(report,indent=2)+'\n')
