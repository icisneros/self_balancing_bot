"""3 mm rear-wall sample in the installed front-view orientation. Print rear counterbores upward."""
from shield import *
import MeshPart,Mesh
s=box(-54,38,0,78,61,3)
s=s.makeFillet(3,[e for e in s.Edges if e.BoundBox.ZLength>2.99])
for x,y,_ in holes:
 u,v=18.08-x,93.84-y
 s=s.cut(cy(u,v,-1,1.45,5)).cut(cy(u,v,-1,4,1.65))
# Windows leave a connected frame with a rigid perimeter and clear solder-side inspection.
for x,y,w,h in [(-42,47,43,39),(-44,88,34,6),(9,48,11,35)]:
 t=box(x,y,-1,w,h,5)
 t=t.makeFillet(2,[e for e in t.Edges if e.BoundBox.ZLength>4.9])
 s=s.cut(t)
assert s.isValid() and len(s.Solids)==1
s.rotate(V(0,0,0),V(0,1,0),180);s.translate(V(24,-38,3))
m=MeshPart.meshFromShape(Shape=s,LinearDeflection=.012,AngularDeflection=.14,Relative=False)
m.write('PostTest.stl')
a=Mesh.Mesh('PostTest.stl')
print('closed',a.isSolid(),a.BoundBox)
assert a.isSolid()
