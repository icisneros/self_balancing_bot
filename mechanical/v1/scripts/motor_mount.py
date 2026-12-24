"""Generate the V1 motor plate. Run with FreeCAD's Python, without -O."""
import FreeCAD as App
import Mesh, Part, Sketcher
from pathlib import Path
from collections import defaultdict

V = App.Vector
ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'source/stl/Motor Mount v2.stl'
TARGET = ROOT / 'parts/MotorMount.FCStd'
# Local XY = (-source Z, source Y), with Z through the plate.
PARAMS = dict(Thickness=2.5, BoreDiameter=12, MotorDiameter=3.5,
              MotorPitch=17, ChassisDiameter=3.5, ChassisPitch=21.2,
              ChassisHeight=12.2)

def contours():
    vertices, triangles = Mesh.Mesh(str(SOURCE)).Topology
    assert {v.x for v in vertices} == {130,132.5}
    faces = [{(round(v.y,9),round(v.z,9)) for v in vertices if v.x == x} for x in (130,132.5)]
    assert faces[0] == faces[1], "STL faces differ"
    edges = set()
    for tri in triangles:
        if all(vertices[i].x == 130 for i in tri):
            for a,b in zip(tri, tri[1:]+tri[:1]):
                edges.symmetric_difference_update([tuple(sorted((a,b)))])
    adj = defaultdict(set)
    for a,b in edges:
        adj[a].add(b)
        adj[b].add(a)
    loops = []
    while adj:
        start = i = min(adj)
        loop = []
        while True:
            v = vertices[i]
            loop.append(V(-v.z,v.y,0))
            nxt = adj.pop(i)
            if start in nxt and len(loop)>2:
                break
            i = min(nxt.intersection(adj))
        loops.append(loop)
    assert sorted(map(len,loops)) == [64,64,64,64,118,195]
    return sorted(loops,key=len,reverse=True)

def outline(sketch):
    boundary = contours()[0]
    curves = [Part.Arc(V(-15,0),V(0,-15),V(15,0))]
    for sign in (-1,1):
        pts = sorted((p for p in boundary if p.x*sign>0 and p.y>0.001),
                     key=lambda p:p.y)
        pts.insert(0,V(sign*15,0))
        pts[-1] = V(sign*12.733354,15)
        spline = Part.BSplineCurve()
        spline.interpolate(pts)
        curves.append(spline)
    curves.append(Part.LineSegment(V(-12.733354,15),V(12.733354,15)))
    for curve in curves:
        idx = sketch.addGeometry(curve)
        sketch.addConstraint(Sketcher.Constraint('Block',idx))

def holes(sketch):
    def dim(kind, args, expr):
        c = sketch.addConstraint(Sketcher.Constraint(kind,*args,
            float(sketch.Document.Parameters.evalExpression(expr).Value)))
        sketch.setExpression('Constraints[%d]'%c, 'Parameters.'+expr if not expr.startswith('-') else '-Parameters.'+expr[1:])
    for X,Y,D in [(None,None,'BoreDiameter'),(None,'MotorPitch / 2','MotorDiameter'),
                  (None,'-MotorPitch / 2','MotorDiameter'),
                  ('ChassisPitch / 2','ChassisHeight','ChassisDiameter'),
                  ('-ChassisPitch / 2','ChassisHeight','ChassisDiameter')]:
        i = sketch.addGeometry(Part.Circle(V(),V(0,0,1),1))
        for axis,expr in [('X',X),('Y',Y)]:
            if expr:
                dim('Distance'+axis,(i,3),expr)
            else:
                sketch.addConstraint(Sketcher.Constraint('Distance'+axis,i,3,0.0))
        dim('Diameter',(i,),D)

def create():
    doc = App.newDocument('MotorMount')
    params = doc.addObject('App::VarSet','Parameters')
    for key,value in PARAMS.items():
        params.addProperty('App::PropertyLength',key,'Plate dimensions')
        setattr(params,key,value)
    body = doc.addObject('PartDesign::Body','Body')
    body.Label = 'Motor Mount v2'
    profile = body.newObject('Sketcher::SketchObject','Outline')
    outline(profile)
    doc.recompute()
    pad = body.newObject('PartDesign::Pad','Plate')
    pad.Profile = profile
    pad.setExpression('Length','Parameters.Thickness')
    doc.recompute()
    cut = body.newObject('Sketcher::SketchObject','HolePattern')
    holes(cut)
    doc.recompute()
    pocket = body.newObject('PartDesign::Pocket','ThroughHoles')
    pocket.Profile = cut
    pocket.Reversed = True
    pocket.Type = 1  # Through all
    doc.recompute()
    for obj in [profile,pad,cut]:
        obj.Visibility = False
    for obj in [profile,pad,cut,pocket,body]:
        print(obj.Name,obj.State,obj.Shape.Volume,getattr(obj,'FullyConstrained',None))
        assert obj.isValid() and not obj.Shape.isNull()
    doc.saveAs(str(TARGET))
    App.closeDocument(doc.Name)

if __name__ == '__main__':
    create()
