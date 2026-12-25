"""Build the Phase 6 decision report from the paginated Markdown on macOS."""
from pathlib import Path
import re
from html import escape
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Paragraph,Table,TableStyle
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib import colors
from PIL import Image
folder=Path(__file__).resolve().parents[1]/'documentation'
for font,suffix in [('V',''),('VB',' Bold')]:
    pdfmetrics.registerFont(TTFont(font,'/System/Library/Fonts/Supplemental/Verdana'+suffix+'.ttf'))
pdfmetrics.registerFontFamily('V',normal='V',bold='VB')
c=Canvas(str(folder/'Phase_6.pdf'),pagesize=(612,842))
c.setTitle('V2 balancer chassis | Phase 6 | B2 Rev 12 selected')
c.setAuthor('Self-balancing robot • Mechanical engineering')
pages=(folder/'Phase_6.md').read_text().strip().split('\n---\n')
assert len(pages)==17
widths={2:[103,198,225],3:[104,84,130,208],8:[204,89,127,106],9:[80,446],
        14:[144,43,120,219],15:[188,198,140],17:[118,190,218]}
def para(t,size,bold=False,col='#19364b',lead=1.38):
    return Paragraph(re.sub(r'\*\*(.*?)\*\*',r'<b>\1</b>',escape(t)),ParagraphStyle('p',fontName='VB' if bold else 'V',fontSize=size,leading=size*lead,textColor=col))
for i,page in enumerate(pages,1):
    color={4:'#187574',5:'#23578a',6:'#a84919',7:'#654584'}.get(i,'#0b6b6b')
    label=page.strip().splitlines()[0][2:]
    c.bookmarkPage(str(i))
    c.addOutlineEntry(label,str(i))
    def render(size,paint):
        y=783
        for p in page.strip().split('\n\n'):
            if p.startswith('!'):
                path=folder/p.split('](')[1][:-1]
                with Image.open(path) as im:w,h=im.size
                bw=min(526,(350 if i==1 else 340)*w/h)
                y-=h*bw/w
                if paint:c.drawImage(str(path),(612-bw)/2,y,bw,h*bw/w)
                y-=13
                continue
            if p.startswith('|'):
                rows=[]
                for j,row in enumerate(p.splitlines()):
                    if j==1:continue
                    rows.append([para(t.strip(),size*.89,j==0 or k==0,'#ffffff' if j==0 else '#18374c',1.3) for k,t in enumerate(row.strip('|').split('|'))])
                t=Table(rows,colWidths=widths[i],style=TableStyle([
                    ('BACKGROUND',(0,0),(-1,0),color),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.HexColor('#eaf3f3'),colors.HexColor('#f5f8fa')]),
                    ('VALIGN',(0,0),(-1,-1),'TOP'),('TOPPADDING',(0,0),(-1,-1),6),('BOTTOMPADDING',(0,0),(-1,-1),6)]))
            else:
                title=p.startswith('# ')
                head=p.startswith('## ')
                t=para(p.lstrip('# '),30 if title and i==1 else 21 if title else 13 if head else size,title or head,color if head else '#162f46')
            y-=t.wrap(526,820)[1]
            if paint:t.drawOn(c,43,y)
            y-=10
        return y
    size=11.4
    while render(size,False)<44:size-=.1
    assert size>=9.2,(i,size)
    print(i,round(size,1),round(render(size,True)))
    c.setFillColor(color)
    c.setFont('VB',8.5)
    c.drawString(43,806,'BALANCER    /    MECHANICAL DESIGN')
    c.drawRightString(569,806,'ORIGINAL CONCEPTS    /    REVIEW 01' if 4<=i<=7 else 'SELECTED    /    B2 REV 12')
    c.setStrokeColor(color)
    c.line(43,796,569,796)
    c.line(43,42,569,42)
    c.drawString(43,24,'PHASE 06     /     ARCHITECTURE SELECTION                  DIMENSIONS IN mm     •     MASS IN kg')
    c.drawRightString(569,24,f'{i:02}   /   {len(pages)}')
    c.showPage()
c.save()

# Keep the relative image references usable after copying the report.
from zipfile import ZipFile,ZIP_DEFLATED
source=folder/'Phase_6.md'
images=[(folder/x).resolve() for x in re.findall(r'!\[.*?\]\((.*?)\)',source.read_text())]
with ZipFile(folder/'Phase_6.zip','w',ZIP_DEFLATED) as bundle:
    for file in [source,source.with_suffix('.pdf'),*images]:
        bundle.write(file,file.relative_to(folder.parent))
