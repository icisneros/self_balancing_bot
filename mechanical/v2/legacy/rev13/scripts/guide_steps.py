"""Assembly order for the picture guide, as data. Run directly to check it against the saved CAD.

Each stage is (parts, start offset). The parts travel in a straight line from the offset to
their installed place. The guide draws the same offsets, so the check covers what it shows.
"""
import FreeCAD as A    # FreeCAD must load first
import os
from collections import Counter
from multiprocessing import get_context
from pathlib import Path

V = A.Vector
FILE = Path(__file__).resolve().parents[1]/'assembly'/'B2_Service.FCStd'
doc = A.openDocument(str(FILE))
# Wires and wire space reservations are left out of the guide.
WIRING = {o.Name for o in doc.Objects if getattr(o,'Module','')=='Routing'} | {'BatteryHarness'}
PARTS = {o.Name:o.Shape for o in doc.Objects if hasattr(o,'Tint') and o.Name not in WIRING}

def pick(*prefixes, where=lambda c:True):
    return [n for n in PARTS if n.startswith(prefixes) and where(PARTS[n].BoundBox.Center)]
def module(name, prefix, where=lambda c:True):
    return [n for n in pick(prefix,where=where) if doc.getObject(n).Module==name]
left, right = (lambda c:c.y>0), (lambda c:c.y<0)

MOTOR_PARTS = lambda s:[n for n in pick(s+'MotorHigh',s+'MotorLow')]
def plate_parts(s, nut): return [n for n in pick(s+'Plate') if n.endswith('Nut')==nut]
def ring(group, plane):
    """Washers of a joint, on the head side or the nut side of an X plane."""
    return module(group,'Washer',lambda c:(c.x>plane))
def back(group, plane):
    return module(group,'Washer',lambda c:(c.x<plane))

STEPS = {
 1: ('tub', [(['MotorTub'],None),
     (pick('RetainerNut',where=left),(0,-14,0)), (pick('RetainerNut',where=right),(0,14,0))]),
 2: ('motors', [(['LeftMotor','RightMotor'],None),
     (['EndPlate001'],(0,24,0)), (['EndPlate'],(0,-24,0)),
     (MOTOR_PARTS('Left'),(0,42,0)), (MOTOR_PARTS('Right'),(0,-42,0))]),
 3: ('tub', [('motors:left',(0,66,0)), ('motors:right',(0,-66,0))]),
 4: ('tub', [(plate_parts('Left',False),(0,26,0)), (plate_parts('Right',False),(0,-26,0)),
     (plate_parts('Left',True),(0,-14,0)), (plate_parts('Right',True),(0,14,0))]),
 5: ('tub', [(['MotorRetainer'],(0,0,42)), (pick('RetainerBolt'),(0,0,66))]),
 6: ('frame', [(['Frame'],None), (['Rocker'],(0,34,0)), (['BezelKeeper'],(0,56,0)),
     (pick('BezelWasher',where=lambda c:c.y>60),(0,72,0)), (pick('BezelBolt'),(0,82,0)),
     (pick('BezelWasher',where=lambda c:c.y<60),(0,-10,0)), (pick('BezelNut'),(0,-18,0))]),
 7: ('tub', [('frame',(0,0,46)),
     (ring('LowerJoint',-10),(34,0,0)), (module('LowerJoint','KitBolt'),(42,0,0)),
     (back('LowerJoint',-10),(-20,0,0)), (module('LowerJoint','KitNut'),(-26,0,0))]),
 8: ('tray', [(['RigidTray'],None), (pick('ArduinoPost','SensorPost','ArduinoStud','SensorStud'),(16,0,0)),
     (pick('ArduinoRear','SensorRear'),(-16,0,0))]),
 9: ('tray', [(['RedBoard'],(22,0,0)), (pick('ArduinoNut'),(40,0,0))]),
 10: ('tray', [(['MotorShield'],(34,0,0))]),
 11: ('tray', [(['IMU'],(18,0,0)), (pick('InsulatingRing'),(34,0,0)), (pick('SensorNut'),(42,0,0))]),
 12: ('tray', [(['Bluetooth'],(20,0,0)), (['RadioBridge'],(36,0,0)),
     (pick('RadioWasher',where=lambda c:c.x<-10),(-12,0,0)), (pick('RadioBolt'),(-22,0,0)),
     (pick('RadioWasher',where=lambda c:c.x>-10),(52,0,0)), (pick('RadioNut'),(59,0,0))]),
 13: ('tub', [('tray',(78,0,0))]),
 14: ('tub', [(back('TrayClamps',-15),(-30,0,0)), (module('TrayClamps','KitBolt'),(-40,0,0)),
     (ring('TrayClamps',-15),(19,0,0)), (module('TrayClamps','KitNut'),(26,0,0))]),
 15: ('tub', [(['CrownFrame'],(0,0,46)),
     (module('UpperJoint','KitNut',left),(0,18,0)), (module('UpperJoint','KitNut',right),(0,-18,0)),
     (module('UpperJoint','KitBolt'),(44,0,0))]),
 16: ('tub', [(['LeftHub'],(0,34,0)), (['RightHub'],(0,-34,0)), (pick('LeftSet','RightSet'),(0,0,16))]),
 17: ('tub', [(['LeftWheel'],(0,30,0)), (['RightWheel'],(0,-30,0)),
     (pick('LeftWheelScrew'),(0,66,0)), (pick('RightWheelScrew'),(0,-66,0))]),
 # Straps bend, so they have no straight path. Step 18 is drawn with the ends open.
 18: ('tub', [(pick('Tie','Overlap'),None)]),
 19: ('tub', [(['Battery'],(72,0,0))]),
 20: ('tub', [(['BatteryFace'],(36,0,0)),
     (module('HatchClamps','KitNut',left),(0,18,0)), (module('HatchClamps','KitNut',right),(0,-18,0)),
     (module('HatchClamps','KitBolt'),(78,0,0))]),
 21: ('tub', [(pick('SeatedCover','FlushField'),(44,0,0)),
     (ring('Clamps',12),(82,0,0)), (module('Clamps','KitBolt'),(90,0,0)),
     (back('Clamps',12),(-54,0,0)), (module('Clamps','KitNut'),(-62,0,0))]),
}

def walk():
    """Yield step, stage, parts, offset and the parts already in that assembly."""
    built = {}
    for n,(asm,stages) in STEPS.items():
        for i,(names,move) in enumerate(stages):
            if isinstance(names,str):
                key,_,side = names.partition(':')
                want = {'left':left,'right':right,'':lambda c:True}[side]
                names = [p for p in built[key] if want(PARTS[p].BoundBox.Center)]
                built[key] = [p for p in built[key] if p not in names]
            assert names,(n,i)
            yield n,i,names,move,list(built.get(asm,[]))
            built.setdefault(asm,[]).extend(names)
    yield None,None,[p for k in built for p in built[k]],None,[k for k in built if built[k]]

def kind(name):
    """Name of the thing you pick up, or None for a sub-feature of one."""
    m = doc.getObject(name).Module
    if name.startswith('KitBolt'): return 'M3x16' if m in ('LowerJoint','UpperJoint','TrayClamps') else 'M3x12'
    if m=='DriveHardware':
        if name.endswith('Head'): return 'M3x12' if 'Plate' in name else 'M3x8'
        return 'M3 nut' if name.endswith('Nut') else None
    for prefix,k in [('KitNut','M3 nut'),('RetainerNut','M3 nut'),('BezelNut','M3 nut'),('RadioNut','M3 nut'),
            ('Washer','M3 washer'),('BezelWasher','M3 washer'),('RadioWasher','M3 washer'),
            ('RetainerBolt','M3x12'),('RadioBolt','M3x12'),('BezelBolt','M3x16'),
            ('ArduinoRear','M2.5x6'),('SensorRear','M2.5x6'),('ArduinoPost','Standoff'),('SensorPost','Standoff'),
            ('ArduinoNut','M2.5 nut'),('SensorNut','M2.5 nut'),('LeftWheelScrew','4-40x3/8'),('RightWheelScrew','4-40x3/8'),
            ('LeftSet','Set screw'),('RightSet','Set screw'),('InsulatingRing','IMU ring'),('EndPlate','Motor plate'),
            ('LeftMotor','Gearmotor'),('RightMotor','Gearmotor'),('LeftHub','Hub'),('RightHub','Hub'),
            ('LeftWheel','Wheel'),('RightWheel','Wheel'),('Tie','Strap'),
            ('ArduinoStud',None),('SensorStud',None),('Overlap',None),('FlushField',None)]:
        if name.startswith(prefix): return k
    return name
def needs(step):
    """Parts to pick up in a step. Assemblies built earlier are not counted again."""
    names = [p for names,_ in STEPS[step][1] if not isinstance(names,str) for p in names]
    return Counter(k for k in map(kind,names) if k)
TOTAL = sum((needs(n) for n in STEPS),Counter())

# Modeled threads overlap on the way in. A screw or nut may pass only its own mating part.
THREADS = [(('LeftMotorHigh','LeftMotorLow'),'LeftMotor'),(('RightMotorHigh','RightMotorLow'),'RightMotor'),
           (('LeftWheelScrew','LeftSet'),'LeftHub'),(('RightWheelScrew','RightSet'),'RightHub'),
           (('ArduinoRear','SensorRear'),'ArduinoPost'),(('ArduinoRear','SensorRear'),'SensorPost'),
           (('ArduinoNut',),'ArduinoStud'),(('SensorNut',),'SensorStud')]
def threaded(a,b):
    return any(a.startswith(p) and b.startswith(q) and (q[-1]!='r' or b==q) for p,q in THREADS)

def sweep(job):
    """Move one part along its path in 1 mm steps. Return tests made and any contacts."""
    n,p,move,fixed = job
    v = V(*move); steps = int(v.Length); tests,hits = 0,{}
    for k in range(steps+1):
        s = PARTS[p].copy(); s.translate(v*(1-k/steps))
        for q in fixed:
            if threaded(p,q) or not s.BoundBox.intersect(PARTS[q].BoundBox): continue
            tests += 1
            if s.common(PARTS[q]).Volume>.01: hits.setdefault((n,p,q),[]).append(round(v.Length*(1-k/steps)))
    return tests,hits

def check():
    # The published screw schedule on sheet 11, plus its washer rule.
    assert TOTAL['M3x8']==4 and TOTAL['M3x12']==16 and TOTAL['M3x16']==9,TOTAL
    assert TOTAL['M3 nut']==25 and TOTAL['M3 washer']==26 and TOTAL['M2.5x6']==6,TOTAL
    jobs = []
    for n,i,names,move,fixed in walk():
        if n is None:
            assert fixed==['tub'],fixed
            assert sorted(names)==sorted(PARTS),set(PARTS)^set(names)
        elif move is not None:
            # Straps stay open until the pack is in.
            fixed = [q for q in fixed if doc.getObject(q).Module!='Strap']
            jobs += [(n,p,move,fixed) for p in names]
    # One known bad move proves the test can fail: the pack through a closed hatch.
    jobs.append(('control','Battery',(72,0,0),['BatteryFace']))
    # Largest parts first, so the workers finish together.
    jobs.sort(key=lambda j:-len(PARTS[j[1]].Faces))
    with get_context('fork').Pool(min(6,os.cpu_count() or 2)) as pool:
        results = pool.map(sweep,jobs,chunksize=1)
    hits = {k:t for _,h in results for k,t in h.items()}
    assert hits.pop(('control','Battery','BatteryFace'),None),'Control move was not detected'
    for key,t in hits.items(): print('BLOCKED',key,'at',max(t),'to',min(t),'mm')
    print(len(PARTS),'modeled items installed once.',sum(t for t,_ in results),'position checks.')
    print(dict(TOTAL))
    assert not hits
    print('Guide order clear')

if __name__=='__main__': check()
