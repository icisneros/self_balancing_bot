"""Verify the saved Bottom.FCStd in FreeCAD Python with VTK and NumPy."""
from bottom import App, Mesh, SOURCE, TARGET, PARAMS, np, V
import MeshPart, Part
from vtkmodules.vtkCommonCore import vtkPoints, reference
from vtkmodules.vtkCommonDataModel import vtkPolyData, vtkCellArray, vtkStaticCellLocator
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

def arrays(mesh):
    vertices, triangles = mesh.Topology
    return np.array([tuple(p) for p in vertices]), np.array(triangles,dtype=np.int64)

def volume(data):
    a,b,c=data[0][data[1]].transpose(1,0,2)
    return np.einsum('ij,ij->',a,np.cross(b,c))/6

def distances(source,target):
    points=vtkPoints()
    points.SetData(numpy_to_vtk(target[0],deep=True))
    cells=vtkCellArray()
    cells.SetData(3,numpy_to_vtkIdTypeArray(target[1].ravel(),deep=True))
    poly=vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    locator=vtkStaticCellLocator()
    locator.SetDataSet(poly)
    locator.BuildLocator()
    v,t=source
    a,b,c=v[t].transpose(1,0,2)
    samples=np.unique(np.vstack([v,(a+b+c)/3,(a+b)/2,(b+c)/2,(a+c)/2]),axis=0)
    cid,sid,d2=reference(0),reference(0),reference(0.)
    closest=[0.,0.,0.]
    ds=[]
    for p in samples:
        locator.FindClosestPoint(p,closest,cid,sid,d2)
        ds.append(d2.get()**0.5)
    print(len(ds),'samples, max',max(ds),'at',samples[np.argmax(ds)],'p95',np.percentile(ds,95))
    return max(ds)

def check(doc,dims):
    doc.recompute()
    obj=doc.BottomEnclosure
    shape=obj.Shape
    assert obj.isValid() and shape.isValid() and len(shape.Solids)==1
    box=shape.optimalBoundingBox()
    assert np.allclose([box.XMin,box.XMax,box.YMin,box.YMax,box.ZMin,box.ZMax],
                       [0,130,-15,37.5,-19,19],atol=1e-4,rtol=0)
    for i in range(1,5):
        bb=doc.getObject('Rib'+str(i)).Shape.BoundBox
        assert abs(bb.XLength-dims['RibWidth'])<1e-5
        assert abs(bb.Center.x-dims[f'Rib{i}Center'])<1e-5
    bores=[f.Surface for f in shape.Faces if isinstance(f.Surface,Part.Cylinder)]
    assert sum(abs(b.Radius-dims['PlateHoleDiameter']/2)<1e-5 for b in bores)==4
    def bore(x,y,z,r,axis):
        assert any(abs(b.Radius-r)<1e-5 and abs(b.Axis.dot(axis))>0.99999
                   and (b.Center-V(x,y,z)).cross(axis).Length<1e-5 for b in bores)
    bore(0,0,0,dims['MotorDiameter']/2,V(1,0,0))
    for sign in [-1,1]:
        bore(0,dims['PlateHeight'],sign*dims['PlatePitch']/2,dims['PlateHoleDiameter']/2,V(1,0,0))
        bore(65+sign*dims['EarPitch']/2,0,0,dims['EarDiameter']/2,V(0,1,0))
    return shape

def verify():
    doc=App.openDocument(str(TARGET))
    shape=check(doc,PARAMS)
    original=arrays(Mesh.Mesh(str(SOURCE)))
    print('Volume STL, CAD, delta %',volume(original),shape.Volume,100*(shape.Volume/volume(original)-1))
    mesh=MeshPart.meshFromShape(Shape=shape,LinearDeflection=0.0005,AngularDeflection=0.03,Relative=False)
    assert mesh.isSolid()
    cad=arrays(mesh)
    print('CAD facets',len(cad[1]),'tessellated volume',volume(cad))
    print('STL to CAD')
    d1=distances(original,cad)
    print('CAD to STL')
    d2=distances(cad,original)
    assert max(d1,d2)<0.01 and abs(shape.Volume/volume(original)-1)<.001
    changed={k:v+0.1 for k,v in PARAMS.items()}
    for name,value in changed.items():
        setattr(doc.Parameters,name,value)
    print('Edited',check(doc,changed).Volume)
    for name,value in PARAMS.items():
        setattr(doc.Parameters,name,value)
    restored=check(doc,PARAMS)
    assert abs(restored.Volume-shape.Volume)<0.001
    print('Restored',restored.Volume)
    App.closeDocument(doc.Name)

if __name__=='__main__':
    verify()
