"""Small sections of the spine for unpowered hardware checks."""
from retain import *
import MeshPart,Mesh
for name,y,z,w,h in [('RegulatorSeat',30,111,21,26),('RadioSeat',21,45,35,50),('ControlSeat',-43,113,67,59)]:
 t=back.common(b(-23,y,z,12,w,h)).removeSplitter()
 print(name,t.isValid(),len(t.Solids),t.BoundBox)
 assert t.isValid() and len(t.Solids)==1
 t.rotate(V(),Y,-90)
 bb=t.optimalBoundingBox(False)
 t.translate(V(-bb.XMin,-bb.YMin,-bb.ZMin))
 file='trial/'+name+'.stl'
 MeshPart.meshFromShape(Shape=t,LinearDeflection=.03,AngularDeflection=.17,Relative=False).write(file)
 assert Mesh.Mesh(file).isSolid()
