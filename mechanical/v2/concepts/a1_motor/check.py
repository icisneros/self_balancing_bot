import FreeCAD as A, Part,json
from pathlib import Path
d=A.openDocument(str(Path('A1-E-Motor.FCStd').resolve()))
for o in d.Objects:
 assert o.Shape.isValid(),o.Name
assert len(d.Spine.Shape.Solids)==1
shield=d.Shield.Shape.childShapes()[0].BoundBox
assert abs(shield.ZMin-40.5)<.01
wires={g:round(28-d.getObject(g).Shape.optimalBoundingBox(False).XMax,2) for g in ['Wire3','Wire4','Wire5','Wire6']}
print(wires)
print('Post positions',[(p.BoundBox.Center.y,p.BoundBox.Center.z) for p in d.Supports.Shape.childShapes()[:2]])
print('shield',shield,'plugs',d.Plugs.Shape.BoundBox)
