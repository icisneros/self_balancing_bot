"""Check conservative bundle solids and sample the cover's service stroke."""
from service_bay import *
fixed={k:s for k,s in parts.items() if groups[k].startswith('Rear')}
lid={k:s for k,s in parts.items() if groups[k].startswith('Lid')}
extra={o.Name:o.Shape for o in base.Objects if hasattr(o,'Tint') and o.Module not in
       ('Carrier','Routing','TrayClamps') and o.Name not in ('Frame','Rocker','SeatedCover','FlushField')}
fail=[]
# Check constituents because spheres overlap cylinders at bends.
components={k:[(s.BoundBox,s) for s in v.Solids] for k,v in {**parts,**extra}.items()}


def check(a,b,dx=0):
    if {a,b} in ({'ShieldBus','ShieldLogic'},{'EncoderPower','Peripherals'}):return  # common jacket at Y branch
    for bound,s in components[a]:
        moved=None
        for obstacle,t in components[b]:
            if bound.XMin+dx>=obstacle.XMax or bound.XMax+dx<=obstacle.XMin:continue
            if bound.YMin>=obstacle.YMax or bound.YMax<=obstacle.YMin:continue
            if bound.ZMin>=obstacle.ZMax or bound.ZMax<=obstacle.ZMin:continue
            if moved is None:moved=shift(s,dx) if dx else s
            v=moved.common(t).Volume
            if v>.001:
                fail.append([a,b,dx,round(v,3)])
                print(fail[-1],flush=True)
                return


for k,s in parts.items():assert s.isValid(),k
assert len(parts['Hook'].fuse(parts['Face']).Solids)==1
for family in (lid,fixed):
    for a,b in combinations(family,2): check(a,b)
for k in fixed:
    if k not in ('Switch','Back'):
        for n in extra: check(k,n)
for dx in range(0,33,4):
    for k in lid:
        for n in (*fixed,*extra):
            if dx and n in extra and base.getObject(n).Module=='Clamps' and (n.startswith('KitBolt') or n in ('Washer005','Washer007','Washer009','Washer011')):continue
            check(k,n,dx)
    for side,key in [(-1,'DriveLoop'),(1,'ControlLoop')]:
        path,length=loop(side,dx)
        assert path.isValid() and abs(length-(57+math.pi*9.5))<.001
        components[key]=[(path.BoundBox,path)]
        for n in (*fixed,*extra):check(key,n)
        for n in lid:check(n,key,dx)
    check('ControlLoop','DriveLoop')
    print('travel',dx,flush=True)
assert not fail,fail
metrics=dict(stroke_mm=32,positions=9,loop_mm=round(length,3),min_bend_radius_mm=9.5)
for a,b in [('Hook','Servo'),('Hook','Headers'),('Hook','ShieldPCB'),('Radio','RadioKeeper'),
            ('ShieldPCB','Adapters'),('RadioKeeper','Switch'),('Regulator','K64F'),('Fuse','K64F')]:
    metrics[a+'_'+b]=round(parts[a].distToShape(parts[b])[0],4)
(dst/'clearance.json').write_text(json.dumps(metrics,indent=2)+'\n')
print(metrics)
