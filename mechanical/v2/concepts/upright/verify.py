import FreeCAD as A,Part,json
from pathlib import Path
report={}
for i in (1,2,3):
 doc=A.openDocument(str(Path('A%d.FCStd'%i).resolve()))
 assert all(o.Shape.isValid() for o in doc.Objects)
 assert doc.Spine.Shape.common(doc.Door.Shape).Volume<.001
 lo=doc.Jumpers.Shape.optimalBoundingBox(False)
 size=Part.makeCompound([o.Shape for o in doc.Objects]).optimalBoundingBox(False)
 report[i]=dict(envelope=[round(v,3) for v in (size.YLength,size.XLength,size.ZLength)],jumper_max_x=round(lo.XMax,3),jumper_to_inner_field=round((36 if i==1 else 32)-lo.XMax,3),valid_groups=len(doc.Objects))
 A.closeDocument(doc.Name)
Path('dimensions.json').write_text(json.dumps(report,indent=2)+'\n')
