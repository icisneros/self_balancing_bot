"""Compare the reopened FreeCAD solid with the STL. Run without -O."""
from motor_mount import App, Part, TARGET, PARAMS, contours
import numpy as np
from scipy.spatial import cKDTree
from math import ceil

STEP = 0.0005  # mm between samples, approximately
loops = [np.array([(p.x,p.y) for p in loop]) for loop in contours()]

def sample_polygon(loop):
    return np.vstack([np.linspace(a,b,ceil(np.linalg.norm(b-a)/STEP),endpoint=False)
                      for a,b in zip(loop,np.roll(loop,-1,axis=0))])

def sample_edges(edges):
    return np.vstack([np.array([(v.x,v.y) for v in edge.discretize(
        Number=1+ceil(edge.Length/STEP))]) for edge in edges])

def area(loop):
    x,y = loop.T
    return abs(x @ np.roll(y,1) - y @ np.roll(x,1))/2

def check(doc, dims):
    doc.recompute()
    assert doc.Outline.FullyConstrained and doc.HolePattern.FullyConstrained
    assert all(o.isValid() for o in (doc.Body,doc.Plate,doc.ThroughHoles,doc.HolePattern))
    solid = doc.Body.Shape
    assert solid.isValid() and len(solid.Solids)==1
    bb = solid.optimalBoundingBox()
    assert np.allclose([bb.XMin,bb.XMax,bb.YMin,bb.YMax,bb.ZMin,bb.ZMax],
                       [-15,15,-15,15,0,dims['Thickness']],atol=1e-5,rtol=0)
    expected = [(0,0,dims['BoreDiameter'])]
    for sign in (-1,1):
        expected.extend([(0,sign*dims['MotorPitch']/2,dims['MotorDiameter']),
                         (sign*dims['ChassisPitch']/2,dims['ChassisHeight'],dims['ChassisDiameter'])])
    for h in (0,dims['Thickness']):
        circles = [e.Curve for e in solid.Edges if isinstance(e.Curve,Part.Circle)
                   and e.isClosed() and abs(e.Curve.Location.z-h)<1e-6]
        actual = [(c.Location.x,c.Location.y,2*c.Radius) for c in circles]
        assert len(actual)==5
        for hole in expected:
            assert min(np.linalg.norm(np.array(a)-hole) for a in actual)<1e-6
    return solid

def verify():
    doc = App.openDocument(str(TARGET))
    solid = check(doc,PARAMS)
    edges = [e for e in solid.Edges if e.BoundBox.ZMax < 1e-5]
    holes = [e for e in edges if e.isClosed()]
    outside = [e for e in edges if not e.isClosed()]
    assert len(outside)==4 and len(holes)==5
    # Both meshes and the CAD plate are straight extrusions. Each boundary
    # is compared separately, so a neighboring hole cannot mask an error.
    print('Boundary | STL to CAD (mm) | CAD to STL (mm)')
    for index,loop in enumerate(loops):
        group = outside
        title = 'Outline'
        if index:
            center = loop.mean(axis=0)
            edge = min(holes,key=lambda e: np.linalg.norm(np.array(tuple(e.Curve.Location)[:2])-center))
            holes.remove(edge)
            group = [edge]
            title = 'Hole (%+.1f, %+.1f)' % tuple(center)
            assert np.linalg.norm(np.array(tuple(edge.Curve.Location)[:2])-center)<1e-5
            assert np.max(abs(np.linalg.norm(loop-center,axis=1)-edge.Curve.Radius))<1e-5
        a,b = sample_polygon(loop),sample_edges(group)
        ab = cKDTree(b).query(a)[0].max()
        ba = cKDTree(a).query(b)[0].max()
        print(f'{title} | {ab:.6f} | {ba:.6f}')
        assert max(ab,ba)<0.005
    volume = (area(loops[0])-sum(map(area,loops[1:])))*2.5
    print(f'STL {volume:.6f} mm³, CAD {solid.Volume:.6f} mm³, delta {(solid.Volume/volume-1)*100:+.6f}%')
    assert abs(solid.Volume/volume-1)<0.0001
    for name,value in PARAMS.items():
        setattr(doc.Parameters,name,value+0.2)
        check(doc,{**PARAMS,name:value+0.2})
        setattr(doc.Parameters,name,value)
        check(doc,PARAMS)
    App.closeDocument(doc.Name)
    print('All seven parameter edits and resets passed.')
if __name__ == '__main__':
    verify()
