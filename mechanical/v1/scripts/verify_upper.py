"""Bidirectional surface checks, edit tests and assembled fit for the upper modules."""
from upper import App, V, ROOT, target, STLS, DIMS
from verify_bottom import arrays, volume, distances
import Mesh, MeshPart, numpy as np

def solid(doc,name):
    doc.recompute()
    assert all(o.isValid() for o in doc.Objects)
    s=doc.getObject(name+'Finished').Shape
    assert s.isValid() and len(s.Solids)==1
    return s

def verify(name):
    doc=App.openDocument(str(target(name)))
    shape=solid(doc,name)
    original=arrays(Mesh.Mesh(str(ROOT/'source/stl'/STLS[name])))
    mesh=MeshPart.meshFromShape(Shape=shape,LinearDeflection=0.0005,AngularDeflection=0.03,Relative=False)
    print(name,'closed',mesh.isSolid(), 'volume',volume(original),shape.Volume,100*(shape.Volume/volume(original)-1))
    cad=arrays(mesh)
    print('STL to CAD')
    d1=distances(original,cad)
    print('CAD to STL')
    d2=distances(cad,original)
    assert mesh.isSolid() and max(d1,d2)<0.01
    assert abs(shape.Volume/volume(original)-1)<1e-5
    reference=shape.copy()
    bbox=shape.optimalBoundingBox(False)
    assert np.allclose([bbox.XMin,bbox.XMax,bbox.YMin,bbox.YMax,bbox.ZMin,bbox.ZMax],
                       [-8.5,121,-23,73,0,38] if name=='Torso' else [-8.5,121,0,60,0,38],atol=1e-5)
    assert all(o.FullyConstrained for o in doc.Objects if o.TypeId=='Sketcher::SketchObject')
    refpoints=[p.Point for p in reference.Vertexes]
    for key,default in DIMS[name].items():
        print('Editing',key,flush=True)
        setattr(doc.Params,key,default+0.1)
        updated=solid(doc,name)
        # A moved port may preserve volume. Compare vertex sets as well.
        assert abs(updated.Volume-reference.Volume)>0.001 or any(
            min((p.Point-q).Length for q in refpoints)>0.001 for p in updated.Vertexes)
        setattr(doc.Params,key,default)
        assert abs(solid(doc,name).Volume-reference.Volume)<1e-5
    App.closeDocument(doc.Name)
    return reference

def joint(lower,upper,y):
    common=lower.common(upper)
    assert common.isValid() and not common.Solids
    for x in [-4.5,117]:
        for part in (lower,upper):
            assert any(abs(e.Length-2*np.pi*1.85)<1e-4 and
                       (e.CenterOfMass-V(x,y,19)).Length<1e-4 for e in part.Edges)
    print('Seam',y,'no solid overlap, both hole pairs aligned')

if __name__=='__main__':
    torso,top=map(verify,DIMS)
    top.translate(V(0,70,0))
    joint(torso,top,70)
    base_doc=App.openDocument(str(target('Bottom')))
    base=base_doc.BottomEnclosure.Shape.copy()
    base.translate(V(-8.75,-56.5,19))
    joint(base,torso,-19)
