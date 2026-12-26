"""Package the issued SVG sheets as embedded TechDraw pages."""
import FreeCAD as App
import TechDraw
from pathlib import Path
from zipfile import ZipFile

import sys
def publish(D,version,names):
    D=Path(D).resolve()
    file=D/(version+'_Drawings.FCStd')
    doc=App.newDocument(version+'_Drawings')
    for i,name in enumerate(names,1):
        page=doc.addObject('TechDraw::DrawPage',f'Sheet{i:02}')
        page.Label=f'{i:02}  {name}'
        template=doc.addObject('TechDraw::DrawSVGTemplate',f'SheetArt{i:02}')
        template.Template=str(D/f'{version}-{i:02}.svg')
        page.Template=template
        doc.recompute()
        assert page.isValid() and template.isValid()
    doc.saveAs(str(file))
    App.closeDocument(doc.Name)
    with ZipFile(file) as z:
        assert len([n for n in z.namelist() if n.lower().endswith('.svg')])==len(names)
    doc=App.openDocument(str(file))
    doc.recompute()
    for i in range(1,len(names)+1):
        p=doc.getObject(f'Sheet{i:02}')
        print(p.Label,p.Template.Width,p.Template.Height,p.Template.State)
        assert p.isValid() and p.Template.isValid() and abs(p.Template.Width.Value-420)<.01 and abs(p.Template.Height.Value-297)<.01
