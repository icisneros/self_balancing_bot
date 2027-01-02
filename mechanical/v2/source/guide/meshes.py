"""Export installed A1-E components for the assembly guide using FreeCAD Python."""
import FreeCAD as A
import Part
import numpy as np
from pathlib import Path
import sys

root = Path(__file__).resolve().parents[2]
for path in sorted((root/'parts').glob('*.FCStd')):
    A.openDocument(str(path))
doc = A.openDocument(str(root/'baseline/assembly.FCStd'))
doc.recompute()
out = {}
for obj in doc.Objects:
    if obj.TypeId not in ('App::Link','Part::Feature'):
        continue
    shapes = obj.Shape.childShapes() if len(obj.Palette)>1 else [obj.Shape]
    colors = list(obj.Palette)
    assert len(shapes)==len(colors), (obj.Name,len(shapes),len(colors))
    for i,(shape,color) in enumerate(zip(shapes,colors)):
        name = f'{obj.Name}.{i}'
        print(name,color,tuple(round(v,2) for v in shape.BoundBox.Center))
        def export(key,s):
            vertices,faces = s.tessellate(.045)
            out[key] = np.array([tuple(v) for v in vertices],dtype='f')[faces]
            out[key+'-color'] = color
        export(name,shape)
        if obj.Name=='MotorTub':
            export('Cut.0',shape.cut(Part.makeBox(25,150,80,A.Vector(17,-75,-20))))
np.savez(sys.argv[1],**out)
