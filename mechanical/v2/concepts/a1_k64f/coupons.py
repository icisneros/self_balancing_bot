"""Small sections of the spine for unpowered hardware checks."""
from retain import *
import MeshPart,Mesh
for name,y,z,w,h in [('ControlSeat',-43,113,67,59),('ControlBay',-69,113,101,59)]:
 t=back.common(b(-23,y,z,36 if name=="ControlBay" else 12,w,h)).removeSplitter()
 print(name,t.isValid(),len(t.Solids),t.BoundBox)
 assert t.isValid() and len(t.Solids)==1
 t.rotate(V(),Y,-90)
 bb=t.optimalBoundingBox(False)
 t.translate(V(-bb.XMin,-bb.YMin,-bb.ZMin))
 file='trial/'+name+'.stl'
 MeshPart.meshFromShape(Shape=t,LinearDeflection=.03,AngularDeflection=.17,Relative=False).write(file)
 assert Mesh.Mesh(file).isSolid()
