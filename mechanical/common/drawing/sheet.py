"""A3 drawing utilities. Input is drawing_geometry.py output. Coordinates in mm."""
import json,sys,math
from pathlib import Path
from xml.sax.saxutils import escape
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from pypdf import PdfReader,PdfWriter

for f,s in [('R',''),('B',' Bold')]:
    fm.registerFont(TTFont(f,'/System/Library/Fonts/Supplemental/Arial'+s+'.ttf'))

def configure(version, directory, geometry, name):
    global G,D,pdf,c,prefix
    prefix=version
    D=Path(directory)
    D.mkdir(parents=True,exist_ok=True)
    G=json.loads(Path(geometry).read_text())
    pdf=D/(version+'_Engineering.pdf')
    c=Canvas(str(pdf),pagesize=(420*mm,297*mm))
    c.setTitle(name)
    return c

ink='#162E40'; teal='#006F74'; grey='#496676'; faint='#B7CCD2'; white='#FFFFFF'
blue='#C4DFEA'; green='#A5DAD3'; gold='#F8D697'
svg=[]
def path(q,col=ink,w=.35,fill=None,dash=False):
    if len(q)<2:return
    c.setStrokeColor(HexColor(col));c.setLineWidth(w*mm);c.setDash([3*mm,1.3*mm] if dash else [])
    p=c.beginPath();p.moveTo(q[0][0]*mm,(297-q[0][1])*mm)
    for x,y in q[1:]:p.lineTo(x*mm,(297-y)*mm)
    if fill:c.setFillColor(HexColor(fill));p.close()
    c.drawPath(p,stroke=1,fill=int(bool(fill)))
    pts=' '.join('%.4f,%.4f'%tuple(a) for a in q)
    svg.append(f'<polyline points="{pts}" fill="{fill or "none"}" stroke="{col}" stroke-width="{w}" stroke-dasharray="{"3,1.3" if dash else "none"}"/>')
def line(x,y,X,Y,*args,**kw):path([(x,y),(X,Y)],*args,**kw)
def rect(x,y,w,h,col=faint,fill=None):
    path([(x,y),(x+w,y),(x+w,y+h),(x,y+h),(x,y)],col,.23,fill)
def txt(x,y,s,h=3.2,col=ink,b=False,a='start'):
    s=str(s);f='B' if b else 'R'
    c.setFillColor(HexColor(col));c.setFont(f,h*mm)
    {'start':c.drawString,'end':c.drawRightString,'middle':c.drawCentredString}[a](x*mm,(297-y)*mm,s)
    svg.append(f'<text x="{x}" y="{y}" fill="{col}" font-family="Arial" font-size="{h}" font-weight="{"bold" if b else "normal"}" text-anchor="{a}">{escape(s)}</text>')
def mid(x,y,s,h=3.2,col=ink,b=False):txt(x,y,s,h,col,b,'middle')
def tag(x,y,s):txt(x,y,s,3.25,teal,True)
def title(x,y,s):mid(x,y,s,3.35,teal,True)
def note(x,y,head,lines):
    tag(x,y,head)
    for i,s in enumerate(lines):txt(x,y+6+i*5.1,s,3.25)
def arrow(x,y,dx,dy):
    path([(x,y),(x+dx*2.5-dy*.48,y+dy*2.5+dx*.48),(x+dx*2.5+dy*.48,y+dy*2.5-dx*.48)],teal,.13,teal)
def dim(x,X,y,Y,s):
    if X<x:x,X=X,x
    for u in (x,X):line(u,y,u,Y+math.copysign(1.5,Y-y),teal,.17)
    line(x,Y,X,Y,teal,.2);arrow(x,Y,1,0);arrow(X,Y,-1,0)
    mid((x+X)/2,Y-1.5,s,3.4,teal,True)
def vert(y,Y,x,X,s):
    if Y<y:y,Y=Y,y
    for u in (y,Y):line(x,u,X+math.copysign(1.5,X-x),u,teal,.17)
    line(X,y,X,Y,teal,.2);arrow(X,y,0,1);arrow(X,Y,0,-1)
    w=fm.stringWidth(str(s),'B',3.4)+2;m=(y+Y)/2
    rect(X-w/2,m-2.6,w,5,white,white);mid(X,m+1.2,s,3.4,teal,True)
def center(x,y,r):
    line(x-r,y,x+r,y,grey,.16);line(x,y-r,x,y+r,grey,.16)
def lead(x,y,X,Y,s):
    line(x,y,X,Y,teal,.24);l=math.hypot(X-x,Y-y);arrow(x,y,(X-x)/l,(Y-y)/l)
    txt(X+2*(1 if X>x else -1),Y+1,s,3.3,teal,True,'start' if X>x else 'end')
def end(num):
    c.showPage()
    (D/f'{prefix}-{num:02}.svg').write_text('<svg xmlns="http://www.w3.org/2000/svg" width="420mm" height="297mm" viewBox="0 0 420 297">'+'\n'.join(svg)+'</svg>')
def table(x,y,widths,rows,h=10):
    for i,row in enumerate(rows):
        Y=y+i*h
        rect(x,Y,sum(widths),h,faint,ink if i==0 else ('#EDF5F6' if i%2 else white))
        X=x
        for s,w in zip(row,widths):
            if X>x:line(X,Y,X,Y+h,faint,.15)
            txt(X+2.3,Y+h/2+1.15,s,3.15,white if not i else ink,i==0)
            assert fm.stringWidth(str(s),'B' if not i else 'R',3.15)<w-3,(s,w)
            X+=w
def clip(q,limits):
    for j,lim,sg in [(0,limits[0],1),(0,limits[1],-1),(1,limits[2],1),(1,limits[3],-1)]:
        r=[]
        for a,b in zip(q[-1:]+q[:-1],q):
            if (a[j]-lim)*sg>=0:r.append(a)
            if (a[j]-lim)*(b[j]-lim)<0:r.append([a[k]+(b[k]-a[k])*(lim-a[j])/(b[j]-a[j]) for k in [0,1]])
        q=r
    return q
def view(key,x,y,k=1,fill=None,crop=None,w=.38):
    for q in G[key]:
        if crop:q=clip(q,crop)
        path([(x+k*a,y-k*b) for a,b in q],ink,w,fill)
def iso(key,x,y,k):
    a,b=zip(*(p for q in G[key] for p in q))
    view(key,x-k*(min(a)+max(a))/2,y+k*(min(b)+max(b))/2,k)

def finish(count):
    c.save()
    reader=PdfReader(str(pdf))
    assert len(reader.pages)==count
    for i,page in enumerate(reader.pages,1):
        assert abs(float(page.mediabox.width)/mm-420)<.01
        assert abs(float(page.mediabox.height)/mm-297)<.01
        writer=PdfWriter()
        writer.add_page(page)
        writer.write(str(D/f'{prefix}-{i:02}.pdf'))
