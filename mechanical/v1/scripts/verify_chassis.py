"""Check saved links, geometry in assembly coordinates, interfaces and edits."""
from chassis import App, V, ROOT, FILE, SOURCES
import MeshPart, Mesh, Part
from verify_bottom import arrays, distances, volume
from build import check_interfaces
from itertools import combinations
from pathlib import Path
from math import pi
import numpy as np

def validate(doc):
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    assert len(doc.Chassis.Shape.Solids)==5
    assert {obj.Name for obj in doc.Chassis.Group}==set(SOURCES)
    for name,(part,feature) in SOURCES.items():
        obj=doc.getObject(name).LinkedObject
        assert obj.Name==feature and Path(obj.Document.FileName).name==part+'.FCStd'
    assert doc.LeftPlate.LinkedObject==doc.RightPlate.LinkedObject

def compare(doc,ref):
    shapes={}
    total=0
    for name in SOURCES:
        shape=doc.getObject(name).Shape.copy()
        assert shape.isValid() and len(shape.Solids)==1
        shapes[name]=shape
        mesh=MeshPart.meshFromShape(Shape=shape,LinearDeflection=0.0005,
                                   AngularDeflection=0.03,Relative=False)
        source=ref.getObject(name).Mesh
        assert mesh.isSolid() and source.isSolid()
        original,cad=arrays(source),arrays(mesh)
        total+=volume(original)
        print(name,volume(original),shape.Volume,'reference to CAD, then CAD to reference')
        # No per-part registration. Each input already includes its world pose.
        a=distances(original,cad)
        b=distances(cad,original)
        assert max(a,b)<.01
    bb=doc.Chassis.Shape.optimalBoundingBox(False)
    assert np.allclose([bb.XMin,bb.XMax,bb.YMin,bb.YMax,bb.ZMin,bb.ZMax],
                       [-19,19,-67.5,67.5,-15,186.5],rtol=0,atol=1e-5)
    print('Reference and model volumes',total,sum(s.Volume for s in shapes.values()))
    return shapes

def joints(shapes):
    def rim(name,center,radius):
        assert any(abs(e.Length-2*pi*radius)<1e-4 and
                   (e.CenterOfMass-center).Length<1e-4 for e in edges[name]), (name,center)
    edges={name:shape.Edges for name,shape in shapes.items()}
    for side,plate in [(1,'LeftPlate'),(-1,'RightPlate')]:
        rim(plate,V(0,65*side,0),6)
        for x in [-10.6,10.6]:
            p=V(x,65*side,12.2)
            rim('Base',p,1.7)
            rim(plate,p,1.75)
        for height,parts in [(37.5,['Base','Torso']),(126.5,['Torso','Cap'])]:
            for name in parts:
                rim(name,V(0,60.75*side,height),1.85)
    print('Eight fasteners and both plate bores aligned')
    for a,b in combinations(shapes,2):
        x,y=shapes[a],shapes[b]
        if not x.BoundBox.intersect(y.BoundBox):
            print(a,b,'disjoint bounds')
            continue
        shared=x.common(y)
        assert shared.isValid() and not shared.Solids,(a,b,shared.Volume)
        print(a,b,'no solid overlap')

def edits(doc):
    # Exercise links in memory only. Never save the test values.
    torso=doc.Torso.LinkedObject.Document
    motor=doc.LeftPlate.LinkedObject.Document
    for delta in (5,0):
        torso.Params.SeamHeight=89+delta
        motor.Parameters.Thickness=2.5+delta/10
        torso.recompute()
        motor.recompute()
        validate(doc)
        assert abs(doc.Cap.Placement.Base.z-126.5-delta)<1e-5
        assert abs(doc.Torso.Shape.BoundBox.ZMax-129.5-delta)<1e-5
        for plate in (doc.LeftPlate,doc.RightPlate):
            assert abs(plate.Shape.BoundBox.YLength-2.5-delta/10)<1e-5
    for gap in (30,0):
        doc.Layout.Separation=gap
        validate(doc)
        assert abs(doc.Cap.Placement.Base.z-126.5-2*gap)<1e-5
        assert abs(doc.Torso.Placement.Base.z-56.5-gap)<1e-5
        assert abs(doc.LeftPlate.Placement.Base.y-65-gap)<1e-5
        assert abs(doc.RightPlate.Placement.Base.y+65+gap)<1e-5
    print('Source edits, exploded view and reset passed')

if __name__=='__main__':
    doc=App.openDocument(str(FILE))
    validate(doc)
    ref=App.openDocument(str(ROOT/'reference/V1_Reference.FCStd'))
    check_interfaces(ref)
    joints(compare(doc,ref))
    edits(doc)
