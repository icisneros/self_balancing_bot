"""Local installation and retention checks in the saved Rev 12 assembly."""
from rebuild import A, V, Part, folder, root, box, cx, cz, moved, bolts, anchors, bore
import json
d=A.openDocument(str(folder/'B2_Service.FCStd'))

parts=[o for o in d.Objects if hasattr(o,'Tint')]
def shape(n):return d.getObject(n).Shape
def combine(names):return Part.makeCompound([shape(n) for n in names])
def hits(s,names):
    return [n for n in names if s.BoundBox.intersect(shape(n).BoundBox) and s.common(shape(n)).Volume>.001]
def gap(a,b):return round(a.distToShape(b)[0],4)
r={}
def put(n,v):
    print(n,v,flush=True)
    r[n]=v
def travel(label,a,names,axis,steps):
    result={}
    for i in steps:
        h=hits(moved(a,**{axis:i}),names)
        if h:result[i]=h
    put(label,dict(samples=steps,hits=result))
fixed=[o.Name for o in parts if o.Module=='Structure']
carrier=[o.Name for o in parts if o.Module=='Carrier']
small=[.1,.25,.5,1,2,3,4,5,6,8,10,12,14,16,20,25,30]
put('baseline IMU socket to rocker',gap(shape('IMUPlug'),moved(shape('Rocker'),1.5-cx,-.0188,110-cz)))
put('new IMU socket to rocker',gap(shape('IMUPlug'),shape('Rocker')))
put('IMU socket to switch blades',gap(shape('IMUPlug'),Part.makeCompound(shape('Rocker').Solids[-4:])))
put('socket to radio',gap(shape('IMUPlug'),shape('Bluetooth')))
put('switch from tray at rest',gap(shape('Rocker'),shape('RigidTray')))
# Conservative continuous sweep of socket plus a straight downward lead reservation.
for extension in [0,8]:
    sweep=box(-5.9,26.34,108.86-extension,52.64,20.32,10+extension)
    put('socket +X 50 sweep, lead extension '+str(extension),dict(hits=hits(sweep,fixed),
        gap_to_rocker=gap(sweep,shape('Rocker')),gap_to_structure=gap(sweep,combine(fixed))))
travel('switch into frame',shape('Rocker'),['Frame'],'y',small)
travel('keeper onto switch',shape('BezelKeeper'),['Frame','Rocker'],'y',small)
put('outward switch travel blocked by keeper',hits(moved(shape('Rocker'),y=.4),['BezelKeeper']))
put('inward switch travel blocked by frame',hits(moved(shape('Rocker'),y=-.4),['Frame']))
travel('IMU socket disconnect',shape('IMUPlug'),fixed+['Bluetooth','RadioBridge','RigidTray','FromPack','ToStack'],'z',[-i for i in small if i<=10])
travel('radio slides off bench tray',shape('Bluetooth'),['RigidTray','RedBoard','MotorShield','IMU'],'x',small)
travel('radio bridge off populated bench tray',shape('RadioBridge'),['Bluetooth','RadioSocket','RigidTray','RedBoard','MotorShield','IMU','RadioBolt','RadioBolt001'],'x',small)
travel('radio plug off tray',shape('RadioSocket'),['RigidTray','RadioBridge','RadioBolt','RadioBolt001','RadioNut','RadioNut001','Frame'],'z',[-i for i in small])
for axis in 'xyz':
    for sign in (-1,1):
        put('radio stop '+axis+str(sign),hits(moved(shape('Bluetooth'),**{axis:sign*.6}),['RadioBridge','RigidTray']))
put('clearance over module',gap(shape('RadioBridge'),shape('Bluetooth').Solids[1]))
for i,(x,z) in enumerate(bolts):
    n='BezelBolt'+('001' if i else '')
    travel(n,shape(n),['Frame','BezelKeeper','Rocker'],'y',small)
    put(n+' nut OD8 x18 from inside',hits(bore(x,36.5,z,4,18,True),['Frame','Rocker']))
    put(n+' nut + washer from front',hits(box(x,51.5,z-3.5,38,3.5,7),['Frame','Rocker']))
    put(n+' head access',hits(bore(x,67.5,z,3.5,40,True),['Frame','Rocker','BezelKeeper','SeatedCover']))
for i,(y,z) in enumerate(anchors):
    n='RadioBolt'+('001' if i else '')
    travel(n,shape(n),['RigidTray','Bluetooth','RadioBridge'],'x',[-j for j in small])
    put(n+' OD8 bench nut tool',hits(bore(-6.3,y,z,4,35),['RedBoard','MotorShield','Bluetooth','RadioBridge','RadioSocket','RigidTray']))
# Local crossing region of the carrier against all switch hardware. Other service
# obstacles are checked separately with retention_check.py --service.
local=[n for n in carrier+['IMUPlug','RadioSocket','ShieldPlug'] if shape(n).BoundBox.YMax>36]
travel('tray and sockets across switch hardware',combine(local),[n for n in fixed if n!='Frame'],'x',[.25,.5]+list(range(1,32))+[36,42,50])
put('motion note','Power harness disconnected and parked. Socket sweep includes no wire bends.')
(root/'analysis/Service.json').write_text(json.dumps(r,indent=2)+'\n')
# Positive stops are expected. All other probes must remain unobstructed.
for name,value in r.items():
    if isinstance(value,dict):assert not value['hits'],name
    if isinstance(value,list):
        stop=name.startswith('radio stop') or 'blocked by' in name
        assert bool(value)==stop,name
assert r['new IMU socket to rocker']>r['baseline IMU socket to rocker']
