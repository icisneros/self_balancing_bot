"""Separate Rev E packaging trial. Run with FreeCAD Python."""
import FreeCAD as A, Part
from shield_layout import shield, grid, transform, HOLES, out, V, box
import json, math
from itertools import combinations

shell=A.openDocument(str(out.parent/'assembly/B2_Service.FCStd'))
old=A.openDocument(str(out/'FRDM_Rear.FCStd'))
doc=A.newDocument('Direct')
parts={}


def add(name,s,c):
    assert s.isValid() and s.Volume>0,name
    o=doc.addObject('Part::Feature',name)
    o.Shape=s
    o.addProperty('App::PropertyString','Tint','Study').Tint=c
    parts[name]=s
    return s


def shaft(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z),V(1,0,0))


def spacer(x,y,z,direction):
    # M2.5 x 5 + 5. Across flats estimated at 4.5. Thread forms omitted.
    r=4.5/math.sqrt(3)
    loop=[V(x,y+r*math.cos(i*math.pi/3),z+r*math.sin(i*math.pi/3)) for i in range(6)]
    body=Part.Face(Part.makePolygon(loop+loop[:1])).extrude(V(5,0,0))
    stud=shaft(x+5 if direction>0 else x-5,y,z,1.25,5)
    return body.fuse(stud)


def moved(s,p):
    t=s.copy()
    t.Placement=p.multiply(t.Placement)
    return t


# Restore wall stock except for the actual USB receptacle and 1 mm relief.
rear=old.RearFrame.Shape.fuse(box(-15,-66.5,78.5,9,11.5,13))
rear=rear.fuse(box(-15,-64,67,9,9,11.5)).removeSplitter()
rear=rear.cut(box(-14,-56.5,81,6,2,10))
# Integral radio support lands, no radio plate. End restraint pending.
for y in (34.5,46.5):
    rear=rear.fuse(box(-19,y,70,3,3,28))
add('Back',rear.removeSplitter(),'4b7282')
for key in ('K64F','AGM01','Adapters','Radio','FlashSweep','Switch'):
    add(key,old.getObject(key).Shape.copy(),old.getObject(key).Tint)
add('BackPosts',Part.makeCompound([spacer(-19,y,z,-1)
    for y in (16.35,-38.25) for z in (124.45,78.21)]),'d8a24a')
# Cover closes along -X. Keep its outer plane at X=26.
pose=transform(180,-2,78,19.5)
cover=shell.SeatedCover.Shape.fuse(shell.FlushField.Shape).removeSplitter()
cover=cover.cut(box(18,-39,50,5,74,59))
posts=[]
heads=[]
for u,v in HOLES:
    _,y,z=pose.multVec(V(0,u,v))
    cover=cover.cut(shaft(22.9,y,z,3.1,1.60))
    cover=cover.cut(shaft(22,y,z,1.45,6))
    posts.append(spacer(19.5,y,z,1))
    heads.append(shaft(16.2,y,z,2.0 if u==15.24 else 2.25,1.7).fuse(shaft(17.9,y,z,1.25,1.6)))
add('Face',cover.removeSplitter(),'7f9ca9')
add('Posts',Part.makeCompound(posts),'e9b448')
add('ScrewHeads',Part.makeCompound(heads),'c4c9d4')
for key,s in shield().items():
    add(key,moved(s,pose),dict(ShieldPCB='126bb1',Terminals='268cc2',Caps='aeb8c1').get(key,'253344'))
# Candidate volumes for C1 across the power entry, wire ferrules and the
# soldered pigtail behind the board. The lead box is routing space only.
add('CapReserve',Part.makeCylinder(4,11.5,V(12,-21.6,110),V(0,1,0)),'99564c')
add('WireExits',Part.makeCompound([box(11,-46,75,5,9.92,12),
                                  box(11,32.461,83,5,9,13),
                                  box(10,-19,104.333,6,7,1.667)]),'57bcb6')
add('LeadSpace',box(-18.5,-51,80,2,9,16),'d87353')
doc.recompute()
keys=list(parts)
report={}
for a,b in combinations(keys,2):
    s,t=parts[a],parts[b]
    if not s.BoundBox.intersect(t.BoundBox):continue
    v=s.common(t).Volume
    assert v<.001,(a,b,v,s.common(t).BoundBox)
for name in ['Back','Face']:
    assert len(parts[name].Solids)==1
for o in shell.Objects:
    if not hasattr(o,'Tint') or o.Module in ('Carrier','Routing','TrayClamps') or o.Name in ('Frame','SeatedCover','Rocker','FlushField'):continue
    for k,s in parts.items():
        if k in ('Back','Switch','Face') or not s.BoundBox.intersect(o.Shape.BoundBox):continue
        assert s.common(o.Shape).Volume<.001,(k,o.Name)
# Body search uses component bounding boxes and an axis-aligned 1 mm allowance.
for x in [19.5,13.5,12.5,4.5]:
    for angle,y,z,room in grid(old,x):
        report[f'{24.5-x:.0f}mm_{angle}deg']=dict(samples=room.size,passes=int((room>=1).sum()),
            best_mm=round(float(room.max()),3))
for h in (5,11,12,20):
    trials=list(grid(old,-19+h,front=False))
    report[f'rear_{h}mm']=dict(samples=sum(g.size for t,y,z,g in trials),
        passes=sum(int((g>=1).sum()) for t,y,z,g in trials),
        best_mm=round(max(float(g.max()) for t,y,z,g in trials),3))
fixed=Part.makeCompound([parts[n] for n in ('K64F','Adapters','AGM01','Radio','Switch')])
mobile=Part.makeCompound([parts[n] for n in keys[keys.index('Posts'):] if n!='LeadSpace'])
report['gap_to_fixed_mm']=round(mobile.distToShape(fixed)[0],4)
report['head_to_servo_mm']=round(parts['ScrewHeads'].distToShape(parts['Servo'])[0],4)
report['head_to_header_mm']=round(parts['ScrewHeads'].distToShape(parts['Headers'])[0],4)
# Removal samples from closed to clear, with cover fasteners undone.
obstacles=Part.makeCompound([fixed,parts['Back'],shell.CrownFrame.Shape,shell.MotorTub.Shape])
for dx in range(0,41,2):
    s=mobile.copy()
    s.translate(V(dx,0,0))
    if s.BoundBox.intersect(obstacles.BoundBox):
        assert s.common(obstacles).Volume<.001,dx
report['removal_samples']=21
for dx in range(0,41,2):
    cover_trial=parts['Face'].copy()
    cover_trial.translate(V(dx,0,0))
    assert cover_trial.common(obstacles).Volume<.001,dx
path=out/'NoCarrier.FCStd'
doc.saveAs(str(path))
A.closeDocument(doc.Name)
saved=A.openDocument(str(path))
for key,s in parts.items():
    t=saved.getObject(key).Shape
    assert t.isValid() and abs(t.Volume-s.Volume)<.001,key
(out/'NoCarrier.json').write_text(json.dumps(report,indent=2)+'\n')
print(report)
