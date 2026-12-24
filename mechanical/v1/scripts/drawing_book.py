"""Package the issued SVG sheets as embedded TechDraw pages."""
import FreeCAD as App
import TechDraw
from pathlib import Path
from zipfile import ZipFile

D=Path(__file__).resolve().parents[1]/'drawings'
file=D/'V1_Drawings.FCStd'
names=['Assembly','Exploded view and BOM','Motor mount','Bottom enclosure',
       'Extended torso','Top cover','Joint sections','Fastener patterns','Assembly steps']
doc=App.newDocument('V1_Drawings')
for i,name in enumerate(names,1):
    page=doc.addObject('TechDraw::DrawPage',f'Sheet{i:02}')
    page.Label=f'{i:02}  {name}'
    template=doc.addObject('TechDraw::DrawSVGTemplate',f'SheetArt{i:02}')
    template.Template=str(D/f'V1-{i:02}.svg')
    page.Template=template
    doc.recompute()
    assert page.isValid() and template.isValid()
doc.saveAs(str(file))
App.closeDocument(doc.Name)
with ZipFile(file) as z:
    print(z.namelist())
doc=App.openDocument(str(file))
doc.recompute()
for i in range(1,10):
    p=doc.getObject(f'Sheet{i:02}')
    print(p.Label,p.Template.Width,p.Template.Height,p.Template.State)
    assert p.isValid() and p.Template.isValid() and abs(p.Template.Width.Value-420)<.01 and abs(p.Template.Height.Value-297)<.01
