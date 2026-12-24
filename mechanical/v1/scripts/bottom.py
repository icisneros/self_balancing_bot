"""Reconstruct the V1 enclosure in the original STL frame (mm)."""
import FreeCAD as App
import Mesh, Part
import numpy as np
from pathlib import Path
from collections import defaultdict
V = App.Vector
ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'source/stl/bottom_v3 v50.stl'
TARGET = ROOT/'parts/Bottom.FCStd'
RIBS = [21.66,43.333,84.68,106.34]

def blank():
    mesh = Mesh.Mesh(str(SOURCE))
    vertices, faces = mesh.Topology
    p = np.array([tuple(v) for v in vertices])
    t = np.array(faces)
    x,y,z = p.T
    def near(a,b):
        return abs(a-b)<1e-4
    def wall(r):
        return r[t].all(axis=1)
    # Remove the six fastener walls and the axial motor passage.
    remove = wall(near(np.hypot(y,z),13))
    for side in (-1,1):
        remove |= wall(near(np.hypot(y-12.2,z-side*10.6),1.7))
        remove |= wall(near(np.hypot(x-65-side*60.75,z),1.85))
    extra = []
    for start in RIBS:
        a,b = [near(x,pos) for pos in (start,start+2)]
        remove |= wall(a) | wall(b) | wall((a|b)&near(y,25.627632))
        # Reconnect the two inside walls over the former rib footprint.
        for sign in [-1,1]:
            def rail(mask):
                ids = np.where(mask & (z*sign>0) & (y>=4.211) &
                               ((np.hypot(y,z)>13.001) | near(y,4.21123)))[0]
                return ids[np.argsort(y[ids])]
            left,right = rail(a),rail(b)
            assert len(left)==len(right)==30
            for i,j,k,l in zip(left,left[1:],right,right[1:]):
                extra.extend([(i,j,k),(k,j,l)])
    tris = t[~remove].tolist()+extra
    edges=set()
    for a,b,c in tris:
        for i,j in [(a,b),(b,c),(c,a)]:
            edges.symmetric_difference_update([tuple(sorted((i,j)))])
    adj=defaultdict(set)
    for i,j in edges:
        adj[i].add(j)
        adj[j].add(i)
    assert all(len(s)==2 for s in adj.values())
    while adj:
        start=i=min(adj)
        ring=[]
        while True:
            ring.append(i)
            nxt=adj.pop(i)
            if start in nxt and len(ring)>2: break
            i=min(nxt.intersection(adj))
        def fill(ids):
            tris.extend((ids[0],a,b) for a,b in zip(ids[1:],ids[2:]))
        if len(ring) in (36,93):
            fill(ring)
        else:
            assert len(ring)==92
            for end in (2.5,127.5):
                arc = sorted([i for i in ring if near(x[i],end)],key=lambda i:z[i])
                fill(arc)
            rails = [sorted([i for i in ring if near(y[i],4.21123) and z[i]*s>0],
                            key=lambda i:x[i]) for s in (-1,1)]
            a,b=rails
            for i,j,k,l in zip(a,a[1:],b,b[1:]):
                tris.extend([(i,j,k),(k,j,l)])
    new = Mesh.Mesh([vertices[i] for tri in tris for i in tri])
    new.harmonizeNormals()
    if new.Volume<0: new.flipNormals()
    assert new.isSolid()
    print('blank mesh',new.CountFacets,new.Volume)
    shell=Part.Shape()
    shell.makeShapeFromMesh(new.Topology,1e-6)
    assert len(shell.Shells)==1
    solid=Part.makeSolid(shell.Shells[0]).removeSplitter()
    print('blank',solid.isValid(),solid.Volume,len(solid.Faces))
    assert solid.isValid() and solid.Volume>0
    return solid

PARAMS = dict(MotorDiameter=26, PlateHoleDiameter=3.4, PlatePitch=21.2,
              PlateHeight=12.2, EarDiameter=3.7, EarPitch=121.5,
              RibWidth=2, **{f'Rib{i}Center':x+1 for i,x in enumerate(RIBS,1)})

def build(shape):
    import Sketcher
    doc=App.newDocument('Bottom')
    params=doc.addObject('App::VarSet','Parameters')
    for k,value in PARAMS.items():
        params.addProperty('App::PropertyLength',k,'Ribs' if k.startswith('Rib') else 'Mounting')
        setattr(params,k,value)
    base=doc.addObject('Part::Feature','ShellBlank')
    base.Label='V1 shell • fixed STL contours'
    base.Shape=shape
    # Overlap the inside of the wall slightly, staying below the outer skin.
    # Profile coordinates are height and half-depth in the original YZ plane.
    half=[(3,12.7),(10,12.8),(15,13.5),(19,14.45),(22,15.45),(25.62763214,16.85)]
    points = [V(h,d,0) for h,d in half]+[V(h,-d,0) for h,d in reversed(half)]
    ribs=[]
    for n in range(1,5):
        sk=doc.addObject('Sketcher::SketchObject',f'WebProfile{n}')
        sk.Placement=App.Placement(V(),App.Rotation(V(1,1,1),120))
        sk.setExpression('Placement.Base.x',f'Parameters.Rib{n}Center - Parameters.RibWidth / 2')
        for a,b in zip(points,points[1:]+points[:1]):
            idx=sk.addGeometry(Part.LineSegment(a,b))
            sk.addConstraint(Sketcher.Constraint('Block',idx))
        rib=doc.addObject('Part::Extrusion',f'Rib{n}')
        rib.Base=sk
        rib.DirMode='Normal'
        rib.Solid=True
        rib.setExpression('LengthFwd','Parameters.RibWidth')
        ribs.append(rib)
    body=doc.addObject('Part::MultiFuse','ReinforcedShell')
    body.Shapes=[base]+ribs
    body.Refine=False
    doc.recompute()
    print('fused',body.State,body.Shape.Volume,len(body.Shape.Solids),flush=True)
    tools=[]
    def drill(name,start,axis,length,param):
        tool=doc.addObject('Part::Cylinder',name)
        tool.Placement=App.Placement(V(*start),App.Rotation(V(0,0,1),V(*axis)))
        tool.Height=length
        tool.setExpression('Radius','Parameters.'+param+' / 2')
        tools.append(tool)
        return tool
    # Break the cylindrical surface just inside both rib roots. A single
    # multiply-trimmed face can produce long chords through the bore in OCC.
    sectors=[]
    for angle,sweep in [(20,140),(160,220)]:
        sector=drill('BoreSector',(-1,0,0),(1,0,0),132,'MotorDiameter')
        sector.Angle=sweep
        sector.Placement=App.Placement(V(-1,0,0),App.Rotation(V(1,0,0),angle)*sector.Placement.Rotation)
        sectors.append(tools.pop())
    tunnel=doc.addObject('Part::MultiFuse','MotorTunnel')
    tunnel.Shapes=sectors
    tunnel.Refine=False
    tools.append(tunnel)
    for sign in ['-','+']:
        for x in [-0.5,127]:
            tool=drill('PlateDrill',(x,0,0),(1,0,0),3.5,'PlateHoleDiameter')
            tool.setExpression('Placement.Base.y','Parameters.PlateHeight')
            tool.setExpression('Placement.Base.z',('' if sign=='+' else '-')+'Parameters.PlatePitch / 2')
        ear=drill('EarDrill',(0,34,0),(0,1,0),5,'EarDiameter')
        ear.setExpression('Placement.Base.x',f'65 mm {sign} Parameters.EarPitch / 2')
    cutters=doc.addObject('Part::Compound','Drills')
    cutters.Links=tools
    result=doc.addObject('Part::Cut','BottomEnclosure')
    result.Base=body
    result.Tool=cutters
    result.Refine=False
    doc.recompute()
    for obj in doc.Objects:
        if obj != params and obj != result: obj.Visibility=False
    result.Visibility=True
    print(result.State,result.Shape.Volume,len(result.Shape.Solids),result.Shape.isValid())
    assert result.isValid() and result.Shape.isValid() and len(result.Shape.Solids)==1
    doc.saveAs(str(TARGET))
    App.closeDocument(doc.Name)

if __name__=='__main__':
    build(blank())
