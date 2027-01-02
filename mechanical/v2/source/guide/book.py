"""Compose the landscape Letter guide from the rendered views."""
from collections import Counter
from pathlib import Path
from math import hypot
import json
import sys
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import simpleSplit
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from PIL import Image
from pypdf import PdfReader
from steps import steps

work = Path(sys.argv[1])
target = Path(sys.argv[2])
fonts = Path('/System/Library/Fonts/Supplemental')
for font,file in [('B','Arial Bold.ttf'),('R','Arial.ttf')]:
    pdfmetrics.registerFont(TTFont(font,str(fonts/file)))
c = Canvas(str(target),pagesize=(792,612),pageCompression=1)
c.setTitle('Self-balancing robot V2 | A1-E assembly guide')
c.setAuthor('Self-balancing robot project')
ink,sky,muted,teal,cream,white = '#1c2b38','#dcebf5','#415d71','#08665f','#fff3c8','#ffffff'
def box(x,y,w,h,fill=white,edge=ink,r=8):
    c.setLineWidth(1.35)
    c.setFillColor(HexColor(fill))
    c.setStrokeColor(HexColor(edge or fill))
    c.roundRect(x,y,w,h,r,fill=1,stroke=int(bool(edge)))
def text(x,y,s,size=11,font='R',color=ink,align='left',limit=None):
    if limit:
        assert pdfmetrics.stringWidth(s,font,size)<=limit,(s,limit)
    c.setFont(font,size)
    c.setFillColor(HexColor(color))
    {'left':c.drawString,'center':c.drawCentredString,'right':c.drawRightString}[align](x,y,s)
def para(x,y,s,w,size=11,leading=14,maxlines=5):
    lines = simpleSplit(s,'R',size,w)
    assert len(lines)<=maxlines,lines
    for i,line in enumerate(lines):
        text(x,y-leading*i,line,size,limit=w+.1)
def page(title):
    n = c.getPageNumber()
    c.bookmarkPage(str(n))
    c.addOutlineEntry(title,str(n))
    box(0,0,792,612,sky,None,0)
    text(24,15,'V2   /   A1-E      •      ASSEMBLY GUIDE',9,'B',muted)
    text(396,15,title,9,'B',muted,'center')
    text(768,14,f'{n:02}   /   15',11,'B',ink,'right')
def arrow(a,b):
    x,y = a
    u,v = b
    l = hypot(u-x,v-y)
    c.saveState()
    c.transform((u-x)/l,(v-y)/l,(y-v)/l,(u-x)/l,x,y)
    p = c.beginPath()
    h = min(8,l*.58)
    p.moveTo(0,-1.85)
    for pt in [(l-h,-1.85),(l-h,-5),(l,0),(l-h,5),(l-h,1.85),(0,1.85)]:
        p.lineTo(*pt)
    p.close()
    c.setStrokeColor(HexColor(white))
    c.setFillColor(HexColor('#e2231a'))
    c.setLineWidth(1)
    c.setLineJoin(1)
    c.drawPath(p,fill=1,stroke=1)
    c.restoreState()
def picture(name,x,y,w,h,arrows=False):
    name = 'tie' if name=='thin' else str(name)
    path = work/(name+'.png')
    with Image.open(path) as im:
        a,b = im.size
    scale = min(w/a,h/b)
    x += (w-scale*a)/2
    y += (h-scale*b)/2
    c.drawImage(str(path),x,y,a*scale,b*scale,mask=[255,255,255,255,255,255] if h==35 else None)
    if arrows:
        for line in json.loads(path.with_suffix('.json').read_text()):
            arrow(*[(x+u*scale,y+(b-v)*scale) for u,v in line])
parts = ['Motor tub','Left motor plate','Right motor plate','Middle frame','Middle cover','Regulator bridge','Rocker keeper','Bluetooth bridge','Battery crown','Battery hatch','Motor retainer']
devices = ['FRDM-K64F','AGM01','Motor shield','HC-05','U1 regulator','Rocker','F1 sleeve','C1 capacitor','Gearmotor','Hub','Wheel','Dummy pack']
labels = {f'p{i}':f'Part {i+1:02}' for i in range(11)}
labels.update({f'p{i+11}':s for i,s in enumerate(['K64F','AGM01','Shield','HC-05','U1','Rocker','F1','C1','Motor','Hub','Wheel','Dummy'])})
labels.update(s8='M3 × 8',s12='M3 × 12',s16='M3 × 16',nut='M3 nut',washer='Ø7',post='Post',bolt='M2.5 × 5',ring='Ø4.5',smallnut='M2.5 nut',set='Set screw',pan='Pan head',tie='3 mm tie',thin='2.5 mm tie',band='Strap')
def items(row):
    for item in filter(None,row.split('|')):
        n,k = item.split()
        yield int(n),k
counts = Counter()
for _,row,_,_ in steps:
    for qty,k in items(row):
        counts[k]+=qty
expected = {f'p{i}':2 if i in [19,20,21] else 1 for i in range(23)}
expected.update(s8=4,s12=16,s16=6,nut=22,washer=16,bolt=7,ring=7,post=7,smallnut=7,pan=4,set=2,tie=2,thin=2,band=2)
assert counts==expected,counts
page('Printed parts')
text(25,562,'Self-balancing robot',26,'B')
text(26,536,'Assembly guide   /   V2 chassis   •   A1-E',14,'B',teal)
picture('robot',32,77,270,438)
text(164,55,'Unpowered prototype assembly',11,'B',ink,'center')
box(319,39,450,549)
text(338,557,'Printed parts',18,'B')
text(750,558,'One of each   /   11 total',11,'B',muted,'right')
for i,name in enumerate(parts):
    x,y = 337+139*(i%3),432-121*(i//3)
    picture(f'p{i}',x,y+19,137,87)
    text(x+68,y+4,f'{i+1:02}  {name}',10.4,'B',ink,'center',137)
box(616,66,133,101,cream,None)
text(627,147,'PRINT CHECK',9,'B',teal)
para(627,130,'Pair the issue 04 tub and frame. Use the issue 05 flat-floor crown.',110,10.3,13)
c.showPage()
page('Parts and preparation')
box(23,359,746,229)
text(39,562,'Electronics and drive',17,'B')
text(750,563,'Quantities per robot   /   Images not to scale',10,'B',muted,'right')
for i,name in enumerate(devices):
    x,y = 32+(i%6)*121,463-(i//6)*96
    k = f'p{i+11}'
    picture(k,x+10,y+20,101,67)
    text(x+60,y+5,f'{counts[k]}×  {name}',10,'B',ink,'center',120)
box(23,39,484,309)
text(39,321,'Hardware and retention',17,'B')
hardware = [('s8','M3 × 8'),('s12','M3 × 12'),('s16','M3 × 16'),('nut','M3 nut, 5.5 AF'),('washer','Ø7 × 0.5 washer'),('pan','4-40 × 3/8 in*'),('set','4-40 × 3/16 in*'),('bolt','M2.5 × 5'),('post','5 mm post + 5 mm stud'),('smallnut','M2.5 nut'),('ring','Ø4.5 × 0.25 insulator'),('thin','2.5 mm tie for F1'),('tie','3 mm tie for C1 / U1'),('band','12 mm pack strap')]
for i,(k,name) in enumerate(hardware):
    x,y = 38+228*(i//7),289-32*(i%7)
    picture(k,x,y-9,38,26)
    text(x+66,y,f'{counts[k]}×',11,'B',ink,'right')
    text(x+76,y,name,10.6,limit=150)
text(39,68,'* Estimated wheel and hub lengths. Match the threads and depth to your hardware.',10,'R',muted)
text(39,52,'Add fitted foam, one supply tie for step 11, extra harness ties and spare ties.',10,'R',muted)
box(518,39,251,309)
text(534,321,'Before you start',17,'B')
for y,title,copy in [
    (296,'Keep power disconnected','Unplug battery and USB. Use an inert pack for all fit and retention checks.'),
    (234,'Gather tools','Match drivers to the heads. Have a slim 5.5 mm nut driver, an M2.5 nut tool, tweezers and flush cutters ready.'),
    (162,'Test the printed seats','Try the five fit samples first. Check the bridge lips, posts, ports and tie slots.'),
    (101,'Read the views','Front is the cover side. Robot left (+Y) is the switch side. Step quantities include both sides. Dimensions are in mm.')]:
    text(534,y,title,11.6,'B',teal)
    para(534,y-15,copy,220,10.5,12.5,4)
c.showPage()
sections = ['Motor plates and saddle nuts','Drive installation','Motor retainer and hubs','Wheels and rocker switch','Lower frame joint','Supply tie and mounting posts','Controller and sensor','Motor shield and capacitor','Bluetooth and regulator','Fuse and harness','Crown and pack retention','Hatch and cover']
for i,(title,row,caption,copy) in enumerate(steps):
    if i%2==0:
        page(sections[i//2])
    x = 23+379*(i%2)
    box(x,39,367,549)
    text(x+14,544,str(i+1),34,'B')
    text(x+65,551,title,17,'B',limit=298)
    group = list(items(row))
    if group:
        width = min(84,339/len(group))
        start = x+(367-width*len(group))/2
        box(start,463,width*len(group),66,cream,None,6)
        for j,(n,k) in enumerate(group):
            cx = start+width*(j+.5)
            picture(k,cx-21,488,42,35)
            text(cx,472,f'{n}× {labels[k]}',9.1,'B',ink,'center',width-1)
    picture(i+1,x+9,157,349,298 if group else 368,True)
    text(x+183.5,138,caption,10.2,'B',teal,'center',350)
    para(x+17,112,copy,333,11.6,14.6,5)
    if i%2:
        c.showPage()
page('Final inspection')
box(23,39,746,549)
text(42,551,'Final inspection',23,'B')
text(751,553,'POWER DISCONNECTED',11,'B',teal,'right')
picture('open',37,89,295,442)
text(185,69,'Open bay with example wire routes',11,'B',muted,'center')
checks = [
('Drive and seams','Turn both wheels. Check for rubbing, loose hubs, trapped encoder leads and gaps at either keyed seam.'),
('Electronics retention','Check all seven posts, the sensor headers and both bridges. Verify that the shield hardware clears copper and no board bows.'),
('Wires and connectors','Verify J26 access with an unconnected plug. Keep J22 empty. Check the switch travel, tie locks, fuse ends and strain relief.'),
('Pack and hatch','Check that the inert pack cannot slide. Verify the lead exit, foam and strap overlap with the hatch installed.'),
('Three service cycles','Remove and refit each cover independently three times. Support the loose nuts and washers. Check for abrasion, pinched leads and shifting boards after each cycle.')]
for i,(title,body) in enumerate(checks):
    y = 502-i*75
    box(349,y-2,12,12,white,teal,2)
    text(370,y,title,13,'B')
    para(370,y-17,body,370,11.2,14,4)
box(345,59,405,80,cream,None)
text(358,119,'Record the fit before powered testing',12,'B')
para(358,101,'Log findings in the V2 bench log. Use the A1-E engineering drawings for dimensions and the Rev E electronics plan for separate electrical qualification. This guide covers mechanical fit only.',376,10.6,13,4)
c.showPage()
c.save()
pdf = PdfReader(target)
assert len(pdf.pages)==15
alltext = ' '.join(p.extract_text() for p in pdf.pages)
assert all(title in alltext for title,*_ in steps)
print('Verified 15 pages, 24 steps and all inventory totals.')
