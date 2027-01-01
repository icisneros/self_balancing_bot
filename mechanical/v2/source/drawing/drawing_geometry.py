"""Extract installed-coordinate linework and section contours from the selected solids."""
import FreeCAD as App
import TechDraw, Part
from pathlib import Path
import sys, json
V=App.Vector
source=Path(sys.argv[1]).resolve()
doc=App.openDocument(str(source/"printed_parts.FCStd"))
out={}
def shape(name):
    return doc.getObject(name).Shape.copy()
def points(e):
    return e.discretize(Deflection=.015) if not isinstance(e.Curve,Part.Line) else [e.valueAt(e.FirstParameter),e.valueAt(e.LastParameter)]
def project(key,solid,direction,up=(0,0,1)):
    s=solid.copy()
    rot=App.Rotation(V(),V(*up),V(*direction),'ZYX').inverted()
    s.Placement=App.Placement(V(),rot)*s.Placement
    groups=TechDraw.projectEx(s,V(0,0,1))
    out[key]=[[(p.x,p.y) for p in points(e)] for i in (0,3) for e in groups[i].Edges if e.Length>.0001]
    print(key,len(out[key]),flush=True)
    assert out[key]
def section(key,names,axis,pos,indices):
    paths=[]
    for name in names:
        for w in name.slice(V(*axis),pos):
            pts=[]
            for e,start in zip(w.OrderedEdges,w.OrderedVertexes):
                ps=points(e)
                if (ps[0]-start.Point).Length>.00001:ps.reverse()
                pts.extend([(p[indices[0]],p[indices[1]]) for p in ps])
            paths.append(pts)
    assert paths
    out[key]=paths

assembly=App.openDocument(str(source/'assembly.FCStd'))
parts=[shape(name) for name in ('MotorTub','LeftMotorPlate','RightMotorPlate',
    'MiddleFrame','MiddleCover','RegulatorBridge','RockerKeeper','BluetoothBridge',
    'BatteryCrown','BatteryHatch','MotorRetainer')]
for name in ('ControlScrews','ShieldScrews','KeeperBolts','CrownBolts','Clamps','PackLimit'):
    centers=[s.optimalBoundingBox(False).Center for s in assembly.getObject(name).Shape.childShapes()]
    out[name]=[[round(c.y,4),round(c.z,4)] for c in centers]
    print(name,out[name],flush=True)
views={'F':((1,0,0),),'L':((0,1,0),),'R':((0,-1,0),),'P':((0,0,1),(-1,0,0)),'I':((1,.72,.54),)}
for i,(solid,letters) in enumerate(zip(parts,['FLI','LFI','RI','FLI','FLI','FLPI','LFI','FLI','FPI','FLI','PRI']),1):
    for v in letters:
        project(str(i)+v,solid,*views[v])
Y=(0,1,0)
Z=(0,0,1)
project('driveEnd',Part.makeCompound(parts[:3]),*views['L'])
section('saddle',[parts[0],parts[10],assembly.LeftRetainerHardware.Shape,assembly.LeftMotor.Shape],Y,24,(0,2))
section('gusset',[parts[0]],Y,52.7,(0,2))
section('split',parts[8:10],Z,179.5,(1,0))
section('seam',[parts[i] for i in (0,3,4,8,9)],Y,61.5,(0,2))
section('key',parts[3:5],Z,85,(1,0))
section('bay',[*parts[8:10],assembly.PackLimit.Shape],Y,0,(0,2))
section('plate',[parts[0],parts[1],*assembly.LeftPlateHardware.Shape.childShapes()[:3]],Z,16,(1,0))
outer=[parts[i] for i in (0,1,2,3,4,6,8,9)]+[assembly.LeftWheel.Shape,assembly.LeftHub.Shape,
    assembly.RightWheel.Shape,assembly.RightHub.Shape,assembly.Switch.Shape]
for v in 'FLI':
    project('outer'+v,Part.makeCompound(outer),*views[v])
project('open',Part.makeCompound([parts[i] for i in (0,1,2,3,5,6,7,8)]),*views['I'])
Path(sys.argv[2]).write_text(json.dumps(out))
