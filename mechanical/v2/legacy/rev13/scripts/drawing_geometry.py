"""Extract installed-coordinate linework and section contours from the selected solids."""
import FreeCAD as App
import TechDraw, Part
from export_stl import jobs
from pathlib import Path
import sys, json
V=App.Vector
source=Path(sys.argv[1]).resolve()
doc=App.openDocument(str(source))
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
        for w in shape(name).slice(V(*axis),pos):
            pts=[]
            for e,start in zip(w.OrderedEdges,w.OrderedVertexes):
                ps=points(e)
                if (ps[0]-start.Point).Length>.00001:ps.reverse()
                pts.extend([(p[indices[0]],p[indices[1]]) for p in ps])
            paths.append(pts)
    assert paths
    out[key]=paths

# Share the slicer job order, quantities and composite cover, before any bed rotations.
assert [stem[:2] for stem, *_ in jobs[:-1]] == [f'{i:02}' for i in range(1,12)]
assert [qty for *_, qty in jobs] == [1]*11+[2]
parts=[]
for _, names, _, _, _ in jobs:
    solid=shape(names[0])
    for name in names[1:]:
        solid=solid.fuse(shape(name)).removeSplitter()
    assert solid.isValid() and len(solid.Solids)==1,names
    parts.append(solid)
views={'F':((1,0,0),),'L':((0,1,0),),'R':((0,-1,0),),'P':((0,0,1),(-1,0,0)),'I':((1,.72,.54),)}
for i,s in enumerate(parts,1):
    for v in 'FLRPI':
        project(str(i)+v,s,*views[v])
section('saddle',['MotorTub','MotorRetainer','RetainerBolt002','RetainerBolt003','RetainerNut002','RetainerNut003','LeftMotor'],(0,1,0),24,(0,2))
section('gusset',['MotorTub'],(0,1,0),52.7,(0,2))
section('split',['CrownFrame','BatteryFace'],(0,0,1),144.5,(1,0))
section('seam',['MotorTub','Frame','CrownFrame','BatteryFace','SeatedCover'],(0,1,0),61.5,(0,2))
section('seat',['Frame','BezelKeeper'],(0,0,1),99,(0,1))
section('key',['Frame','SeatedCover'],(0,0,1),85,(1,0))
section('bay',['CrownFrame','BatteryFace','Battery'],(0,1,0),0,(0,2))
section('plate',['MotorTub','EndPlate001','LeftPlateFrontNut','LeftPlateFrontShank','LeftPlateFrontHead'],(0,0,1),16,(1,0))
# External shell and running gear only. Routing and internal stack omitted for clarity.
outer=[parts[i] for i in (0,1,2,3,4,6,8,9)]+[shape(n) for n in ('LeftWheel','RightWheel','LeftHub','RightHub','Rocker')]
for v in 'FLI':
    project('outer'+v,Part.makeCompound(outer),*views[v])
for key,idx in [('open',[0,1,2,3,5,6,7,8]),('top',[8,9])]:
    project(key,Part.makeCompound([parts[i] for i in idx]),*views['I'])
Path(sys.argv[2]).write_text(json.dumps(out))
