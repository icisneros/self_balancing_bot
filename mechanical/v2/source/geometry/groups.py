import FreeCAD as A, Part
from pathlib import Path

def save_groups(name, groups):
 doc=A.newDocument()
 for group,items in groups.items():
  obj=doc.addObject('Part::Feature',group)
  obj.Shape=Part.makeCompound([a for a,c in items])
  obj.addProperty('App::PropertyStringList','Palette').Palette=[c for a,c in items]
 doc.recompute()
 doc.saveAs(str(Path(name+'.FCStd').resolve()))
 A.closeDocument(doc.Name)
