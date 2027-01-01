"""Small bench fit coupons. STL coordinates in mm, first-layer face at Z=0."""
from rebuild import A,V,folder,root,box
import MeshPart,Mesh,json
d=A.openDocument(str(folder/'B2_Service.FCStd'))
samples=root/'prototypes/samples'
samples.mkdir(parents=True,exist_ok=True)
items={}
for n,cut,axis,angle in [
        ('Frame',box(-14,55,72,26,13,54),V(1,0,0),90),
        ('BezelKeeper',None,V(1,0,0),90),
        ('RigidTray',box(-16,14,58,8,39,53),V(0,1,0),-90),
        ('RadioBridge',None,V(0,1,0),90)]:
    a=d.getObject(n).Shape.copy()
    if cut:a=a.common(cut).removeSplitter()
    assert a.isValid() and len(a.Solids)==1
    a.rotate(V(),axis,angle)
    b=a.optimalBoundingBox(False)
    a.translate(V(-b.XMin,-b.YMin,-b.ZMin))
    mesh=MeshPart.meshFromShape(Shape=a,LinearDeflection=.025,AngularDeflection=.15,Relative=False)
    path=samples/(n+('_coupon' if cut else '')+'.stl')
    mesh.write(str(path))
    check=Mesh.Mesh(str(path))
    assert check.isSolid() and check.Volume>0 and abs(check.Volume/a.Volume-1)<.002
    items[path.name]=[round(x,3) for x in (b.XLength,b.YLength,b.ZLength)]
print(items,flush=True)
(samples/'Sizes_mm.json').write_text(json.dumps(items,indent=2)+'\n')
