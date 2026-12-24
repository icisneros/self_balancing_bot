"""Export visible TechDraw projections and true cut contours in millimeters."""
from chassis import App, FILE, V
import TechDraw, Part, MeshPart
from pathlib import Path
import json,sys
import numpy as np
from shapely.geometry import Polygon
from shapely.ops import unary_union

doc=App.openDocument(str(FILE))
doc.recompute()
assert doc.Layout.Separation.Value==0
shapes={o.Name:o.Shape.copy() for o in doc.Chassis.Group}
out={}
def coords(e):
    if isinstance(e.Curve,Part.Line):
        return [e.valueAt(e.FirstParameter),e.valueAt(e.LastParameter)]
    return e.discretize(Deflection=.006)
def project(key,shape,eye,up=(0,0,1),base=False):
    s=shape.copy()
    rot=App.Rotation(V(),V(*up),V(*eye),'ZYX').inverted()
    s.Placement=App.Placement(V(),rot)*s.Placement
    paths=[]
    if base:
        # Faceted shell has thousands of triangulation edges. Retain the
        # projected silhouette and openings instead of drawing facet seams.
        v,t=MeshPart.meshFromShape(Shape=s,LinearDeflection=.003,AngularDeflection=.08,Relative=False).Topology
        p=np.array([tuple(a)[:2] for a in v]).round(5)[t]
        polys=[Polygon(q) for q in p]
        u=unary_union([q for q in polys if q.area>1e-9]).buffer(.0001).buffer(-.0001).simplify(.007)
        paths=[list(r.coords) for r in [u.exterior,*u.interiors] if r.length>.1]
    else:
        groups=TechDraw.projectEx(s,V(0,0,1))
        for i in (0,3):
            for e in groups[i].Edges:
                if e.Length>.0001:
                    paths.append([(p.x,p.y) for p in coords(e)])
    out[key]=paths
    print(key,len(paths),s.optimalBoundingBox(False),flush=True)

def section(key,name,axis,pos,indices):
    paths=[]
    for w in shapes[name].slice(V(*axis),pos):
        pts=[]
        for e,start in zip(w.OrderedEdges,w.OrderedVertexes):
            ps=coords(e)
            if (ps[0]-start.Point).Length>.00001: ps.reverse()
            pts.extend([(p[indices[0]],p[indices[1]]) for p in ps])
        paths.append(pts)
    out[key]=paths
    print(key,len(paths),flush=True)

for name,s in shapes.items():
    if name=='RightPlate':continue
    for label,eye,up in [('F',(1,0,0),(0,0,1)),('L',(0,1,0),(0,0,1)),
                         ('R',(0,-1,0),(0,0,1)),('P',(0,0,1),(-1,0,0)),
                         ('U',(0,0,-1),(1,0,0)),('I',(1,-.86,.65),(0,0,1))]:
        if name=='Base' and label in ['I','P','U']:continue
        project(name+label,s,eye,up,name=='Base')
for name in ['Torso','Cap','Base']:
    section(name+'Ax',name,(1,0,0),0,(1,2))
    section(name+'Mid',name,(0,1,0),0,(0,2))
section("BaseEnd","Base",(0,1,0),64,(0,2))
section('BasePlan','Base',(0,0,1),36,(1,0))
section('BaseRibs','Base',(0,0,1),20,(1,0))
section('TorsoPlan','Torso',(0,0,1),60,(1,0))
section('CapLoop','Cap',(0,1,0),57,(0,2))
Path(sys.argv[1]).write_text(json.dumps(out))
