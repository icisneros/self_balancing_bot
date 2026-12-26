"""Compare a saved standalone B2 assembly with a clean rebuild."""
import FreeCAD as App
import sys
from math import isclose

def read(file):
    doc=App.openDocument(file)
    result={}
    for obj in doc.Objects:
        if not hasattr(obj,'Tint'):
            continue
        shape=obj.Shape
        b=shape.optimalBoundingBox()
        result[obj.Name]=((obj.Module,obj.Tint,len(shape.Solids)),
            (b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax,shape.Volume,shape.Area))
    App.closeDocument(doc.Name)
    return result

before,after=map(read,sys.argv[1:])
assert before.keys()==after.keys(),before.keys()^after.keys()
assert len(after)==176
for name,(identity,values) in before.items():
    actual,measurements=after[name]
    assert identity==actual,(name,identity,actual)
    for a,b in zip(values,measurements):
        assert isclose(a,b,rel_tol=1e-9,abs_tol=1e-4),(name,a,b)
print(len(after),'objects match the saved B2 assembly')
