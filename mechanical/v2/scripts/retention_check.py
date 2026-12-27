"""Static, tool and service checks for the selected B2 assembly."""
from rebuild import A,V,Part,disc,box,root,folder,Y,mounts,CAPTIVE,GAP
from bay_metrics import measure
import json
d=A.openDocument(str(folder/'B2_Service.FCStd'))
parts=[o for o in d.Objects if hasattr(o,'Tint')]
assert d.RadioSocket.Shape.isValid() and d.RadioSocket.Shape.Volume>0
def hits(s,others):
    return [o.Name for o in others if s.BoundBox.intersect(o.Shape.BoundBox)
            and s.common(o.Shape).Volume>.001]
r=dict(static=[],tools=[],motion=[],areas=[],gaps={})
for i,o in enumerate(parts):
    assert o.Shape.isValid() and o.Shape.Solids,o.Name
    if o.Name in ('MotorTub','Frame','CrownFrame','RigidTray','SeatedCover','BatteryFace','MotorRetainer'):
        print(o.Name,len(o.Shape.Solids),flush=True)
        assert len(o.Shape.Solids)==1
    for p in hits(o.Shape,parts[:i]):r['static'].append([o.Name,p])
print(r,flush=True)
def probe(g,y,z,rear,front,tray=False):
    others=[o for o in parts if o.Module!=g and not (tray and o.Module in ['Skin','Clamps','Routing'])]
    probes={'rear':disc(rear-50.5,y,z,4 if tray else 5,50),
            'front':disc(front+.5,y,z,4,50),
            'rear washer':disc(rear-50,y,z,3.5,50),'front washer':disc(front,y,z,3.5,50)}
    if not tray:
        probes['front handle']=disc(front+50.5,y,z,12,60)
        probes['rear handle']=disc(rear-110.5,y,z,12,60)
    if g in CAPTIVE:
        # The nut loads from the side and its slot holds it. Only the driver needs access.
        probes={k:s for k,s in probes.items() if k.startswith('front')}
    elif not tray:probes['side']=box(rear-2.9,y-3.5 if y>0 else y-23.5,z-3.5,2.9,27,7)
    for label,s in probes.items():
        for p in hits(s,others):r['tools'].append([g,y,z,label,p])
    for x in (rear,front-.1):
        ring=disc(x,y,z,3.5,.1).cut(disc(x,y,z,1.8,.1))
        r['areas'].append(round(sum(ring.common(o.Shape).Volume for o in others if ring.BoundBox.intersect(o.Shape.BoundBox))/.1,3))
# Independent installed Z coordinates and bearing faces from sheet 11.
for group,z,rear,front in [('LowerJoint',45,-15.5,-4.5), ('UpperJoint',150,-15.5,-4.5),
                           ('Clamps',61,8,16), ('Clamps',131,8,16), ('HatchClamps',167,8,16)]:
    for y in (-Y,Y):
        probe(group,y,z,rear,front)
for y,z in mounts:probe('TrayClamps',y,z,-22,-12,True)
# Crown nuts: slide in from the side, then resist rotation and push-out.
r['captive_nuts']=0
for nut in [o for o in parts if o.Module in CAPTIVE and o.Name.startswith('KitNut')]:
    c=nut.Shape.BoundBox.Center
    for t in (0,.5,1,2,3,4,6,8,10):
        s=nut.Shape.copy()
        s.translate(V(0,t if c.y>0 else -t,0))
        assert not hits(s,[d.CrownFrame]),(nut.Name,t)
    turned=nut.Shape.copy()
    turned.rotate(c,V(1,0,0),30)
    pushed=nut.Shape.copy()
    pushed.translate(V(-.5,0,0))
    assert hits(turned,[d.CrownFrame]) and hits(pushed,[d.CrownFrame]),nut.Name
    r['captive_nuts']+=1
assert r['captive_nuts']==4
# Both covers must clear their upper and lower edges by the design gap.
r['cover_edge_gap_mm']=GAP
for cover,fixed in [(d.SeatedCover,[d.MotorTub,d.CrownFrame]),(d.BatteryFace,[d.CrownFrame])]:
    for sign in (-1,1):
        for shift,expected in ((GAP-.01,False),(GAP+.05,True)):
            s=cover.Shape.copy()
            s.translate(V(0,0,sign*shift))
            assert bool(hits(s,fixed))==expected,(cover.Name,sign*shift)
print(r,flush=True)
for group,removed,delta in [('Hatch',['HatchClamps'],[.3,1,4,8,14,25,40]),
                            ('Cell',['Hatch','HatchClamps','Strap'],[.3,1,4,8,14,25,40,65,85]),
                            ('Skin',['Clamps'],[.3,1,3,5,10,16,25,40]),
                            ('Carrier',['TrayClamps','Skin','Clamps','Routing'],[.3,1,3,5,7,9,11,13,16,19,22,25,31,40,48])]:
    s=Part.makeCompound([o.Shape for o in parts if o.Module==group])
    for dx in delta:
        t=s.copy()
        t.translate(V(dx,0,0))
        for p in hits(t,[o for o in parts if o.Module not in removed+[group]]):
            r['motion'].append([group,dx,p])
    print(group,r['motion'],flush=True)
for moving,fixed in [(d.CrownFrame,d.Frame),(d.Frame,d.MotorTub)]:
    for travel in [.5,3,6,12,20]:
        t=moving.Shape.copy()
        t.translate(V(0,0,travel))
        if hits(t,[fixed]):r['motion'].append([moving.Name,travel,fixed.Name])
for a,b in [('Tie','BatteryHarness'),('Tie001','BatteryHarness'),('Overlap001','BatteryHarness'),('Tie001','FromPack'),('Overlap','BatteryFace')]:
    r['gaps'][a+'-'+b]=round(d.getObject(a).Shape.distToShape(d.getObject(b).Shape)[0],3)
print(r,flush=True)
r['cover_gaps_mm']={n:round(d.getObject(n).Shape.distToShape(d.SeatedCover.Shape)[0],3)
                        for n in ['ShieldPlug','ShieldTurn','MotorShield','IMUPlug']}
r.update(measure(d))
(root/'analysis/Checks.json').write_text(json.dumps(r,indent=2)+'\n')
assert not any(r[k] for k in ('static','tools','motion'))
assert all(abs(a-28.306)<.01 for a in r['areas'])
