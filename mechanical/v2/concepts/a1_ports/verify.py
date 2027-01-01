import FreeCAD as A,Part,json,math
from pathlib import Path
out={}
for name in ['A1-E','A1-N']:
 doc=A.openDocument(str(Path(name+'.FCStd').resolve()))
 def get(g):return doc.getObject(g).Shape
 for o in doc.Objects:assert o.Shape.isValid(),(name,o.Name)
 assert len(get('Spine').Solids)==1
 whole=Part.makeCompound([o.Shape for o in doc.Objects]).optimalBoundingBox(False)
 assert len(get('Controller').childShapes())==(53 if name=='A1-E' else 51)
 usb=get('Controller').childShapes()[17].BoundBox
 t=get('Bends').optimalBoundingBox(False)
 out[name]=dict(groups=len(doc.Objects),size_mm=[round(x,3) for x in (whole.YLength,whole.XLength,whole.ZLength)],J26_recess=round(68+usb.YMin,3),J26_z=round(usb.Center.z,3),wire_field_gap=round(28-t.XMax,3),fuse_route=round(sum(a.Volume/(math.pi*1.15**2) for a in get('FuseLead').Solids),2),switch_z=get('Switch').childShapes()[0].BoundBox.Center.z)
 A.closeDocument(doc.Name)
Path('verification.json').write_text(json.dumps(out,indent=2)+'\n')
