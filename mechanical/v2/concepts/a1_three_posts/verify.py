import FreeCAD as A,Part,json
from pathlib import Path
out={}
for name in ['A1-E-3','Shield23']:
 doc=A.openDocument(str(Path(name+'.FCStd').resolve()))
 for o in doc.Objects:assert o.Shape.isValid(),o.Name
 if name=='A1-E-3':
  assert len(doc.Standoffs.Shape.Solids)==len(doc.Screws.Shape.Solids)==len(doc.RearNuts.Shape.Solids)==3
  assert len(doc.Spine.Shape.Solids)==1
  assert not doc.getObject('Supports')
  assert len(doc.VMcapacitor.Shape.Solids)==1
 out[name]=sum(len(o.Shape.Solids) for o in doc.Objects)
 A.closeDocument(doc.Name)
s=Part.read(str(Path('Shield23.step').resolve()))
out['step']=len(s.Solids)
assert s.isValid() and out['step']==out['Shield23'],out
Path('readback.json').write_text(json.dumps(out,indent=2)+'\n')
