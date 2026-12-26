"""Check embedded templates in a relocated book without adjacent SVG files."""
import FreeCAD as App
import TechDraw
import sys
from pathlib import Path

doc=App.openDocument(sys.argv[1])
doc.recompute()
pages=doc.findObjects('TechDraw::DrawPage')
assert len(pages)==int(sys.argv[2])
for page in pages:
    template=page.Template
    assert page.isValid() and template.isValid()
    assert abs(template.Width.Value-420)<.01 and abs(template.Height.Value-297)<.01
    assert Path(template.PageResult).stat().st_size>500
print('Reopened',len(pages),'embedded A3 sheets')
