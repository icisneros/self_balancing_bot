"""Render exploded A1-E views with common/drawing/studio.cpp.

Arguments are the work directory (model.npz and studio) and optional view names.
Offsets separate the parts for illustration, not a motion simulation.
"""
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from PIL import Image

work = Path(sys.argv[1])
with np.load(work/'model.npz') as archive:
    data = dict(archive)
groups = {}
for key in data:
    if '-' not in key:
        groups.setdefault(key.split('.')[0], []).append(key)
tints = dict(MotorTub='567fa4', Cut='567fa4', LeftMotorPlate='89b7d7',
             RightMotorPlate='89b7d7', MotorRetainer='ff8b22', Spine='b5c8d5',
             Door='28a590', Crown='35a08f', Hatch='547fa6', BuckBridge='ff8420',
             RadioBridge='ff8420', RockerKeeper='ff8420', PackLimit='415987',
             LeftWheel='424d58', RightWheel='424d58', Switch='db4131')
front = (1,.48,.36)
side = (.57,1,.42)
straight = (1,.001,.01)
zero = (0,0,0)
printed = 'MotorTub LeftMotorPlate RightMotorPlate Spine Door BuckBridge RockerKeeper RadioBridge Crown Hatch MotorRetainer'
shield = 'PCB Land Tails SMD Drivers Protection Reset Passives Cans Terminals Pins VIN BentPins Sockets HeaderSolder'
drive = 'LeftMotor RightMotor LeftMotorPlate RightMotorPlate LeftMotorScrews RightMotorScrews'
base = 'MotorTub '+drive+' LeftPlateHardware RightPlateHardware MotorRetainer LeftRetainerHardware RightRetainerHardware'
wheels = 'LeftHub RightHub LeftWheel RightWheel LeftWheelHardware RightWheelHardware'
switch = 'Spine Switch RockerKeeper SwitchHardware'
posts = 'ControlPosts ControlNuts Standoffs RearNuts'
control = 'Controller ControlScrews ControlScrewsWashers'
boards = posts+' '+control+' AGM01 '+shield+' ShieldScrews ShieldScrewsWashers'
radio = 'HC05 RadioBridge KeeperBolts KeeperNuts'
power = 'VMCap CapTie Regulator BuckBridge BuckTie FuseSleeve FuseTies'
bay = switch+' '+boards+' '+radio+' '+power
complete = base+' '+wheels+' LowerJointHardware '+bay+' Door Clamps Crown CrownBolts Hatch PackLimit PackBands'
assert set(groups)-set(complete.split()) == set('Cut Elbows Housings Bends FuseLead Plugs Wire3 Wire4 Wire5 Wire6 MotorExits PlugAllowance BendAllowance U1PlugSpace PCMReserve'.split())

def view(label, fixed, eye=front, moves=(), arrows=(), focus=None, size=(900,830)):
    if len(sys.argv)>2 and str(label) not in sys.argv[2:]:
        return
    print(label,flush=True)
    rows = []
    for names,offset in [(fixed,zero),*moves]:
        for group in names.split():
            for key in groups.get(group,[group]):
                t = data[key]+np.asarray(offset,'f')
                name = key.split('.')[0]
                color = tints.get(name,str(data[key+'-color']))
                rgb = (np.array(list(bytes.fromhex(color)))/255.)**2.2
                if name.endswith('Hardware') or name.endswith('Screws') or name in ('Clamps','CrownBolts','KeeperBolts'):
                    rgb = [.17,.22,.28]
                rows.append(np.column_stack((t.reshape(-1,9),np.broadcast_to(rgb,(len(t),3)))).astype('f'))
    mesh = np.vstack(rows)
    e = np.array(eye)/np.linalg.norm(eye)
    r = np.cross([0,0,1],e)
    r /= np.linalg.norm(r)
    axes = np.array([r,np.cross(e,r)]).T
    pts = mesh[:,:9].reshape(-1,3)@axes
    center = (pts.min(0)+pts.max(0))/2
    scale = max(np.ptp(pts,axis=0)/size)*1.07
    if focus:
        center = np.array(focus[0])@axes
        scale = focus[1]/size[0]
    def project(point):
        return ((np.array(point)@axes-center)/scale*[1,-1]+np.array(size)/2).tolist()
    lines = [[project(a),project(b)] for a,b in arrows]
    (work/f'{label}.json').write_text(json.dumps(lines))
    args = [work/'studio',*map(str,[*size,6,*eye,1,*center,scale])]
    raw = subprocess.check_output(args,input=mesh.tobytes())
    im = Image.frombytes('RGB',size,raw)
    im.save(work/f'{label}.png')

def indexed(name,indices):
    return ' '.join(f'{name}.{i}' for i in indices)

def pair(suffix,indices):
    return ' '.join(indexed(s+suffix,indices) for s in ('Left','Right'))

nuts = pair('RetainerHardware',[1,3])
view(1,'Cut',(1,.27,1.35),[(indexed(s+'RetainerHardware',[1,3]),(0,-14*k,0)) for s,k in [('Left',1),('Right',-1)]],
     [((x,k*12,-6),(x,k*23,-6)) for x in [-17,17] for k in [-1,1]])
view(2,'LeftMotor',(1,.52,.39),[('LeftMotorPlate',(0,23,0)),('LeftMotorScrews',(0,45,0))],
     [((0,101,z),(0,92,z)) for z in [-8.5,8.5]]+[((0,87,0),(0,71,0))])
view(3,'MotorTub '+nuts,front,[(s+'Motor '+s+'MotorPlate '+s+'MotorScrews',(0,66*k,0)) for s,k in [('Left',1),('Right',-1)]],
     [((0,k*106,0),(0,k*69,0)) for k in [-1,1]])
view(4,'Cut '+drive,(1,.81,1.1),[(indexed('LeftPlateHardware',[0,1,3,4]),(0,31,0)),('LeftPlateHardware.2 LeftPlateHardware.5',(0,-21,0))],
     [((x,y,16),(x,t,16)) for x in [-16,16] for y,t in [(86,69),(43,58)]],((0,67,10),110))
view(5,'Cut '+drive+' '+nuts+' LeftPlateHardware RightPlateHardware',(1,.42,.54),
     [('MotorRetainer',(0,0,44)),(pair('RetainerHardware',[0,2]),(0,0,70))],
     [((x,y,60),(x,y,51)) for x in [-17,17] for y in [-24,24]]+[((0,y,30),(0,y,8)) for y in [-24,24]])
view(6,base,side,[('LeftHub',(0,27,0)),('LeftWheelHardware.2',(0,27,23))],
     [((0,96,0),(0,83,0)),((0,102,23),(0,102,8))],((0,84,6),92))
view(7,base+' LeftHub LeftWheelHardware.2',(1,.5,.36),[('LeftWheel',(0,37,0)),('LeftWheelHardware.0 LeftWheelHardware.1',(0,67,0))],
     [((0,109,0),(0,85,0))]+[((i,138,i),(i,122,i)) for i in [-4.49,4.49]],((0,108,0),112))
view(8,'Spine',(.75,1,.28),[('Switch',(0,37,0)),('RockerKeeper',(0,57,0)),('SwitchHardware.0 SwitchHardware.4',(0,87,0)),
     ('SwitchHardware.2 SwitchHardware.6',(0,66,0)),('SwitchHardware.1 SwitchHardware.5 SwitchHardware.3 SwitchHardware.7',(0,-16,0))],
     [((-2.5,83,134),(-2.5,66,134))]+[((-2.5,137,z),(-2.5,126,z)) for z in (117,151)],((0,91,134),123))
view(9,base+' '+wheels,front,[(switch,(0,0,47))],[((0,y,83),(0,y,55)) for y in [-61,61]])
view(10,base+' '+switch,(1,.79,.36),[(indexed('LowerJointHardware',[2,6]),(36,0,0)),(indexed('LowerJointHardware',[1,5]),(13,0,0)),
     (indexed('LowerJointHardware',[0,3,4,7]),(-18,0,0))],[((22,61.5,45),(5,61.5,45))],((0,59,45),90))
view(11,'Spine',straight,arrows=[((-20,41,177),(-20,32,166)),((-20,17,177),(-20,25.6,166))],focus=((-20,29,162),57))
view(12,switch,(1,.62,.32),[('ControlPosts Standoffs',(27,0,0)),('ControlNuts RearNuts',(-18,0,0))],
     [((2,y,z),(-15,y,z)) for y,z in [(-37,166),(17,166),(-36,119),(17,119),(3,43),(-48,58),(4,91)]])
view(13,'Spine '+posts,(1,.85,.34),[('Controller',(47,0,0)),('ControlScrewsWashers',(61,0,0)),('ControlScrews',(81,0,0))],
     [((60,y,z),(49,y,z)) for y,z in [(-37,166),(17,166),(-36,119),(17,119)]],((20,-11,142),166))
view(14,'Spine '+posts+' '+control,(1,.94,.29),[('AGM01',(44,0,0))],[((40,y,142),(13,y,142)) for y in [-34,12]],((13,-10,142),137))
view(15,'Spine '+posts,(1,.77,.43),[(shield,(44,0,0)),('ShieldScrewsWashers',(60,0,0)),('ShieldScrews',(79,0,0))],
     [((58,y,z),(47,y,z)) for y,z in [(3,43),(-48,58),(4,91)]],((20,-16,68),156))
view(16,'Spine '+shield+' VMCap CapTie',(1,.18,.53),focus=((-13,6,98),63))
view(17,'Spine',(1,-.73,.3),[('HC05',(24,0,0)),('RadioBridge',(48,0,0)),('KeeperBolts',(75,0,0)),('KeeperNuts',(-13,0,0))],
     [((47,y,84),(36,y,84)) for y in [26.8,51.2]]+[((7,39,63),(-10,39,63))],((14,39,69),104))
view(18,'Spine HC05 RadioBridge',(1,-.87,.4),[('Regulator',(21,0,0)),('BuckBridge',(42,0,0))],
     [((21,43,116),(10,43,116)),((0,43,116),(-12,43,116))],((6,43,115),78))
view(19,switch+' Regulator BuckBridge BuckTie FuseSleeve FuseTies',(1,-.23,.24),focus=((-15,42,139),83))
view(20,bay+' Plugs Wire3 Wire4 Wire5 Wire6 Elbows Housings Bends FuseLead',(1,.12,.15))
view(21,bay,front,[('Crown',(0,0,42)),(indexed('CrownBolts',[0,2]),(44,0,42)),(indexed('CrownBolts',[1,3]),(0,0,42))],
     [((0,y,217),(0,y,193)) for y in [-61,61]])
view(22,'Crown PackLimit PackBands',(1,.35,.65))
view(23,'Crown PackLimit PackBands',(1,.58,.42),[('Hatch',(49,0,0)),(indexed('CrownBolts',[4,6]),(79,0,0)),(indexed('CrownBolts',[5,7]),(0,0,0))],
     [((67,y,202),(30,y,202)) for y in [-61,61]])
view(24,bay,(1,.76,.33),[('Door',(62,0,0)),(indexed('Clamps',[2,6,10,14]),(96,0,0)),
     (indexed('Clamps',[1,5,9,13]),(76,0,0)),(indexed('Clamps',[0,3,4,7,8,11,12,15]),zero)],
     [((94,y,z),(79,y,z)) for y in [-61,61] for z in [61,166]])
view('robot',complete,(1,.57,.27),size=(900,1510))
for i,name in enumerate(printed.split()+['Controller','AGM01',shield,'HC05','Regulator','Switch','FuseSleeve','VMCap','LeftMotor','LeftHub','LeftWheel','PackLimit','PackBands']):
    view(f'p{i}',name,side if i in [1,16,19,20,21] else (.57,-1,.42) if i==2 else front,size=(400,330))
for name,part in [('nut','LeftRetainerHardware.1'),('s8',indexed('LeftMotorScrews',range(4))),('s12','LeftRetainerHardware.0'),('s16','LowerJointHardware.2'),('washer','Clamps.0'),('post','ControlPosts.0'),('bolt','ShieldScrews.0'),('ring','ShieldScrewsWashers.0'),('set','LeftWheelHardware.2'),('pan','LeftWheelHardware.0'),('tie','BuckTie'),('band','PackBands.0'),('smallnut','ControlNuts.0')]:
    view(name,part,(1,.45,.54) if name in ['s8','pan','s12','set','nut'] else side,size=(190,150))
view('open',base+' '+wheels+' LowerJointHardware '+bay+' Crown CrownBolts.0 CrownBolts.1 CrownBolts.2 CrownBolts.3 PackLimit PackBands Plugs Wire3 Wire4 Wire5 Wire6 Elbows Housings Bends FuseLead',(1,.19,.16),size=(850,1290))
