"""Rebuild and validate the fixed V1 mesh reference using FreeCAD Python."""
import FreeCAD as App
import pathlib
from itertools import combinations
import Mesh
import Part

ROOT = pathlib.Path(__file__).resolve().parents[1]
FILE = ROOT / "reference" / "V1_Reference.FCStd"
V = App.Vector
# Fusion (width, up, depth) -> robot (forward, left, up).
rotation = App.Rotation(V(1, 1, 1), 120)
# Offsets in source axes, before rotation. All lengths in mm.
pieces = [
    ("Base", "bottom_v3 v50", (-65, 0, 0)),
    ("Torso", "torso_v1_extended_19mm", (-56.25, 56.5, -19)),
    ("Cap", "top_v3 v3", (-56.25, 126.5, -19)),
    ("LeftPlate", "Motor Mount v2", (-65, 0, 0)),
    ("RightPlate", "Motor Mount v2", (-65, 0, 0)),
]

def build():
    doc = App.newDocument("V1_Reference")
    for name, source, offset in pieces:
        obj = doc.addObject("Mesh::Feature", name)
        obj.Label = name + " | " + source
        obj.Mesh = Mesh.Mesh(str(ROOT / "source" / "stl" / (source + ".stl")))
        pose = App.Placement(rotation.multVec(V(*offset)), rotation)
        if name == "RightPlate":
            pose = App.Placement(V(), App.Rotation(V(0,0,1), 180)) * pose
        obj.Placement = pose
    doc.recompute()
    doc.saveAs(str(FILE))
    App.closeDocument(doc.Name)

def check_interfaces(doc):
    # Verify each circular rim on both sides of every joint in world coordinates.
    def rim(name, axis, center, radius):
        points = doc.getObject(name).Mesh.Topology[0]
        ring = [p for p in points if abs(p[axis]-center[axis]) < 0.001
                and abs((p-center).Length-radius) < 0.001]
        assert len(ring) >= 36, (name,center,len(ring))
        assert (sum(ring,V()) / len(ring) - center).Length < 0.001

    for sign, plate in [(1,"LeftPlate"),(-1,"RightPlate")]:
        for z, pair in [(37.5,("Base","Torso")), (126.5,("Torso","Cap"))]:
            for name in pair:
                rim(name,2,V(0,sign*60.75,z),1.85)
        for x in [-10.6,10.6]:
            center = V(x,sign*65,12.2)
            rim("Base",1,center,1.7)
            rim(plate,1,center,1.75)

def validate(doc):
    check_interfaces(doc)
    solids = {}
    for name, source, _ in pieces:
        mesh = doc.getObject(name).Mesh
        assert mesh.isSolid()
        bb = mesh.BoundBox
        print(name, bb, mesh.CountFacets, flush=True)
        shape = Part.Shape()
        shape.makeShapeFromMesh(mesh.Topology, 1e-6)
        assert len(shape.Shells) == 1
        solid = Part.makeSolid(shape.Shells[0]).removeSplitter()
        assert solid.isValid() and solid.Volume > 0
        solids[name] = solid
    for a,b in combinations(solids,2):
        x,y = solids[a],solids[b]
        if not x.BoundBox.intersect(y.BoundBox):
            print(a,b,"separate bounds")
            continue
        common = x.common(y)
        assert common.isValid() and not common.Solids, (a,b,common.Volume)
        print(a,b,"no solid overlap",flush=True)

if __name__ == "__main__":
    build()
    validate(App.openDocument(str(FILE)))
