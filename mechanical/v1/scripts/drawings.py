"""A3 V1 drawing set. Input is drawing_geometry.py output. Coordinates in mm."""
import json,sys,math
from pathlib import Path
from xml.sax.saxutils import escape
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from pypdf import PdfReader,PdfWriter

D=Path(__file__).resolve().parents[1]/'drawings'
D.mkdir(exist_ok=True)
G=json.load(open(sys.argv[1]))
for f,s in [('R',''),('B',' Bold')]:
    fm.registerFont(TTFont(f,'/System/Library/Fonts/Supplemental/Arial'+s+'.ttf'))
pdf=D/'V1_Engineering.pdf'
c=Canvas(str(pdf),pagesize=(420*mm,297*mm))
c.setTitle('V1 balancing robot | Chassis engineering drawings')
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
def start(n,name,scale,code):
    global num
    num=n;svg.clear();c.setLineJoin(1)
    c.bookmarkPage(code);c.addOutlineEntry(name,code)
    rect(8,8,404,281,grey)
    txt(15,20,name,6.6,ink,True)
    txt(405,19,'V1   /   SELF-BALANCING ROBOT      •      '+code,3.6,teal,True,'end')
    line(8,26,412,26,grey,.32);line(8,268,412,268,grey,.32)
    for x,s,t in [(15,'DESIGN BASIS','Reconstructed V1   /   Nominal geometry'),(121,'UNITS','mm   •   kg'),(165,'SCALE AT A3',scale),(226,'STATUS','Reference   /   See CAD for profiles'),(319,'REVISION','A'),(365,'SHEET',f'{n:02}   /   09')]:
        if x!=15:line(x-6,268,x-6,289,faint,.2)
        txt(x,275,s,2.65,grey,True);txt(x,283,t,3.6,ink,True)
def end():
    c.showPage()
    (D/f'V1-{num:02}.svg').write_text('<svg xmlns="http://www.w3.org/2000/svg" width="420mm" height="297mm" viewBox="0 0 420 297">'+'\n'.join(svg)+'</svg>')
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
def base(x,y,k=1):
    view('BaseF',x,y,k)
    for h,r in [(25,56),(35,56.25)]:line(x-r*k,y-h*k,x+r*k,y-h*k,ink,.24)
def front(x,y,k=1,gap=0):
    base(x,y,k)
    for sign in [-1,1]:
        rect(x+sign*(66.25*k+gap)-1.25*k,y-15*k,2.5*k,30*k,ink)
    view('TorsoF',x,y-gap,k)
    view('CapF',x,y-gap*2,k)
def iso(key,x,y,k):
    a,b=zip(*(p for q in G[key] for p in q))
    view(key,x-k*(min(a)+max(a))/2,y+k*(min(b)+max(b))/2,k)

def mounted(key,x,y):
    for q in G[key]:
        if min(p[1] for p in q)<37.499 or max(p[1] for p in q)>126.501:continue
        path([(x+a,y-b) for a,b in q])
def ring(x,y,r,col=ink):
    path([(x+r*math.cos(i*math.pi/40),y+r*math.sin(i*math.pi/40)) for i in range(81)],col)
def balloon(x,y,X,Y,n):
    line(x,y,X,Y,teal,.25);rect(X-5,Y-5,10,10,teal,white);mid(X,Y+1.4,n,4,teal,True)

start(1,'Chassis assembly','1:1','GA-01')
x=112;y=226
base(x,y);mounted('TorsoF',x,y);view('CapF',x,y)
for a in [44.5,177]:rect(a,211,2.5,30,ink)
line(39,y,185,y,grey,.19,dash=True)
dim(44.5,179.5,241,253,'135')
dim(55.75,168.25,53,35,'112.5')
vert(39.5,241,44,25,'201.5')
vert(99.5,188.5,176.75,192,'89')
vert(39.5,99.5,168.25,192,'60')
vert(188.5,241,179,192,'52.5')
title(x,263,'FRONT   /   +X')
for xx,key,label in [(239,'R','USB   /   −Y'),(304,'L','SWITCH   /   +Y')]:
    for q in G['Base'+key]:
        if min(p[1] for p in q)<-14:
            path([(xx+a,y-b) for a,b in q])
    view('LeftPlate'+key,xx,y)
    mounted('Torso'+key,xx,y);view('Cap'+key,xx,y)
    center(xx,y,8)
    title(xx,263,label)
dim(220,258,241,253,'38')
vert(39.5,226,323,338,'186.5')
note(351,49,'AXLE DATUM',['Origin at the midpoint','of the motor bores.','X forward, Y left, Z up.'])
note(351,90,'SCOPE',['Five printed pieces.','Wheels, electronics','and hardware omitted.'])
note(351,132,'SHEET INDEX',['02   Exploded view','03   Motor mount','04   Base','05   Torso','06   Top','07   Joint sections','08   Hole locations','09   Assembly steps'])
note(351,210,'PRINTING',['Use A3 at 100%.','Read stated values.','Do not scale profiles.'])
end()

start(2,'Exploded assembly and bill of materials','1:1','GA-02')
front(121,245,1,12)
for yy in [(206,199),(104,95)]:
    for xx in [60.25,181.75]:line(xx,yy[0],xx,yy[1],grey,.18,dash=True)
for xx,X in [(41.5,56),(186,200.5)]:line(xx,245,X,245,grey,.18,dash=True)
for a in [(147,46,205,42,'04'),(145,143,205,132,'03'),(94,221,28,207,'02'),(42,241,23,237,'01'),(200,241,215,230,'01')]:balloon(*a)
tag(230,40,'PRINTED COMPONENTS    /    5 PIECES')
table(230,46,[14,72,20,66],[['ID','Description','Qty','Source model'],['01','Motor mounting plate','2','MotorMount.FCStd'],['02','Bottom enclosure','1','Bottom.FCStd'],['03','Extended torso','1','Torso.FCStd'],['04','Top cover','1','Top.FCStd']],10)
tag(230,111,'FASTENING LOCATIONS    /    HARDWARE EXCLUDED FROM CAD')
table(230,117,[65,20,87],[['Interface','Qty','Hardware to confirm'],['Plate to enclosure','4','Screw and retention method'],['Bottom to torso','2','Through-screw and nut'],['Torso to top','2','Through-screw and nut']],10)
note(230,175,'PROCUREMENT CHECK',['Quantities count fastening positions. Confirm thread, length, washers and','nut clearance on the original robot. The four motor-to-plate holes are','separate from these eight chassis positions. See sheet 08.'])
note(230,211,'BUILD RECORD',['Material, infill and mass are unspecified. Record actual part masses in kg','after printing. Use the same plate model on each end of the axle.'])
txt(230,253,'Separation shown for clarity. Hardware and suspension cord omitted.',3.2,grey)
end()

start(3,'01    Motor mounting plate','5:1','PT-01')
x=120;y=144
view('LeftPlateL',x,y,5)
for a,b in [(0,0),(0,8.5),(0,-8.5),(-10.6,12.2),(10.6,12.2)]:center(x+a*5,y-b*5,34 if a==b==0 else 12)
dim(45,195,128,40,'30')
dim(67,173,83,56,'21.2')
vert(69,219,120,24,'30')
vert(83,144,173,210,'12.2')
vert(101.5,186.5,120,39,'17')
lead(141.21,165.21,183,212,'Ø12 THRU')
title(120,242,'OUTBOARD FACE   /   2 REQUIRED')
view('LeftPlateF',-91,144,5)
dim(234,246.5,69,55,'2.5')
title(240,242,'EDGE')
iso('LeftPlateI',328,93,3)
title(328,155,'AXONOMETRIC   /   3:1')
note(269,175,'OPENINGS',['4 × Ø3.5 through. Two holes above the bore attach the plate','to the base. The pair on the vertical centerline faces the motor.'])
note(269,202,'PROFILE',['Lower edge R15 about the axle. The two upper shoulder curves','are fitted splines. Use the CAD contour for reproduction.'])
note(269,229,'ORIENTATION',['Keep the flat edge above the axle. Install the second plate','by rotating the first 180° about the robot’s vertical axis.'])
end()

start(4,'02    Bottom motor enclosure','2:1','PT-02')
base(154,121,2)
dim(24,284,121,162,'130')
vert(46,151,284,298,'52.5')
title(154,37,'FRONT   /   AXLE AT Z = 0')
line(19,121,289,121,grey,.19,dash=True)
view('BaseEnd',355,107,2)
title(355,50,'END SECTION   /   Y = 64')
for a in [-10.6,10.6]:center(355+2*a,82.6,5)
center(355,107,7)
lead(373.38,125.38,388,139,'Ø26')
note(311,154,'MOTOR PASSAGE',['Continuous bore through four ribs.','For end holes see sheet 08.'])
view('BaseRibs',154,213,2)
dim(24,67.32,213,173,'21.66')
title(154,259,'HORIZONTAL SECTION   /   Z = 20   /   RIB FACES')
note(310,195,'RIBS   /   4 × 2 WIDE',['Left faces measured from the −Y end','along the axle at 21.66, 43.333,','84.68 and 106.34.'])
note(310,229,'SHELL',['38 overall depth. Preserve the original','faceted contours. See sheet 07 for','the recessed torso seat.'])
end()

start(5,'03    Extended torso','1:1 unless noted','PT-03')
view('TorsoF',96,173)
dim(39.75,152.25,46.5,35,'112.5')
vert(43.5,139.5,41.25,18,'96')
vert(46.5,135.5,160.75,173,'89')
title(96,151,'FRONT   /   INCLUDING BOTH LIPS')
for x,key,name,low,h,ofs,wid in [(221,'R','USB',45,12,10.2,11),(333,'L','SWITCH',27,19,12.75,12.5)]:
    view('Torso'+key,x,173)
    a=x-19+ofs if key=='R' else x+19-ofs-wid
    b=173-56.5-low
    dim(a,a+wid,b-h,35,str(wid))
    vert(b-h,b,x+19,x+30,str(h))
    vert(b,135.5,x+19,x+42,str(low+19))
    title(x,151,name+' SIDE')
view('TorsoP',121,211,1.5)
dim(23.875,218.125,211,251,'129.5 OVER TABS')
vert(182.5,239.5,205.375,230,'38')
title(121,173,'UPPER END   /   1.5:1')
note(247,174,'PORT LOCATIONS',['Heights above the lower seam locate the bottom edge.','From the −X face, the USB opening starts at 10.2 and','the switch opening starts at 12.75. Both pass through.'])
note(247,205,'GUIDES AND STOPS',['Two internal guides project 3 from the side walls. Each is','1 thick and starts 7 from the −X face. The 1.6 high stop','ends 17 above the lower seam.'])
note(247,236,'INTERFACES',['Shell wall 2.5. Upper lip 3, lower lip 4. Refer to sheet 07','for the seats and sheet 08 for the fastening pattern.'])
end()

start(6,'04    Top cover and suspension loops','As marked','PT-04')
view('CapF',126,327,1.5)
dim(69.75,182.25,47.25,36,'75')
vert(47.25,137.25,223.125,239,'60')
vert(47.25,67.5,41.625,19,'13.5')
dim(41.625,210.375,137.25,149,'112.5')
title(126,161,'FRONT   /   1.5:1')
view('CapU',126,203,1.5)
title(126,244,'UNDERSIDE   /   1.5:1')
view('CapLoop',324,944,5,blue,crop=(-12,12,164,182))
title(324,121,'LOOP SECTION   /   Y = 57   /   5:1')
note(260,137,'SUSPENSION   /   TWO LOOPS',['Each loop projects 2.2 beyond the side wall. The outer width','is 8 and the opening is 4 between the straight legs. The two','legs are each 2 wide. Use the model for the curved profile.'])
note(260,176,'ROOF AND SOCKET',['Roof rise 13.5 over a run of 18.75 on each end. The 2.5 wall','continues normal to the slope. Socket depth 3.5, inset 0.9.','See sheet 07 for the torso fit.'])
note(260,216,'BEFORE SUSPENDING',['Inspect both printed loops for cracks and layer separation.','The model provides no load rating. Use a separate restraint','and keep people clear during tuning.'])
end()

start(7,'Mating sections and nominal clearances','As marked','SE-01')
for x,z,lo,hi,name,a,b in [(69,37.5,'Base','Torso','LOWER',4,4.5),(198,126.5,'Torso','Cap','UPPER',3,3.5)]:
    title(x,39,name+' SEAM   /   10:1')
    for key,color in [(lo,blue),(hi,green)]:
        view(key+'Mid',x-170,110+10*z,10,color,(15.8,20,z-5.8,z+5.8))
    line(x-41,110,x+40,110,grey,.16,dash=True)
    sign=1 if name=='LOWER' else -1
    vert(110,110+sign*10*a,x-5,x-34,str(a))
    vert(110,110+sign*10*b,x+11,x+36,str(b))
    dim(x-5,x+20,110-sign*58,181,'2.5')
    title(x,197,'LIP '+str(a)+'    /    SOCKET '+str(b))
tag(265,39,'FASTENING TABS    /    5:1')
for n,key in enumerate(['Torso','Cap']):
    view(key+'Ax',-6,110+5*126.5,5,[blue,green][n],(53,67,119,134))
line(297.75,77,297.75,142,grey,.2,dash=True)
dim(288.5,307,97.5,64,'Ø3.7')
vert(97.5,122.5,317.75,335,'5')
note(343,82,'TAB STACK',['2 × 2.5 nominal.','Allow additional length','for the nut, washers','and thread engagement.'])
note(265,160,'SECTION PLANES',['Wall details cut through Y = 0 at the +X face.','Material below each seam is blue. Material above','is green. The tab section cuts the upper joint at','X = 0 on the +Y side.'])
line(17,209,401,209,faint,.25)
note(18,222,'AXIAL FIT',['Both sockets leave 0.5 beyond the lip tip when the seam faces meet.','A visible gap at the seam may indicate trapped wiring or print distortion.'])
note(224,222,'LATERAL FIT',['Nominal clearance at each long wall is 0.6. The bottom socket','varies slightly at its ends. Do not infer a manufacturing tolerance.'])
end()

start(8,'Fastener patterns and hole coordinates','As marked','IF-01')
title(147,38,'TORSO TAB PATTERN   /   BOTH SEAMS   /   2:1')
view('TorsoP',147,104,2)
for x in [25.5,268.5]:center(x,104,8)
dim(25.5,268.5,104,53,'121.5')
line(14,104,280,104,grey,.16,dash=True)
center(147,104,7)
note(291,50,'SEAM HOLES',['2 × Ø3.7 through each mating face.','Centers at X = 0, Y = ±60.75.','Lower seam Z = 37.5.','Upper seam Z = 126.5.'])
note(291,99,'COORDINATE FRAME',['Origin at axle midpoint. All coordinates','in mm. Positive Y points toward the','switch side. Each row applies on both','ends where indicated.'])
line(18,152,402,152,faint,.22)
view('LeftPlateL',78,210,3)
for a,b in [(0,0),(0,8.5),(0,-8.5),(-10.6,12.2),(10.6,12.2)]:center(78+a*3,210-b*3,7)
title(78,263,'PLATE   /   +Y END   /   3:1')
table(144,168,[70,33,31,39,40,40],[['Feature','X','Y face','Z','Hole Ø','Count'],['Base end','±10.6','±65','12.2','3.4','4'],['Plate to base','±10.6','±65','12.2','3.5','4'],['Plate to motor','0','±65','±8.5','3.5','4'],['Plate bore','0','±65','0','12','2'],['Motor tunnel','0','±65','0','26','1 bore']],10)
note(144,241,'HARDWARE SELECTION',['Use both signs independently. Base and plate end holes share four fastener axes. Confirm thread, retention and','length on the actual hardware. Clearance-hole diameter does not specify a thread.'])
end()

start(9,'Chassis assembly and inspection','Reference views','WI-01')
def step(x,y,n,head,body):
    rect(x,y-6,11,10,teal,teal);mid(x+5.5,y+1,n,3.8,white,True)
    txt(x+16,y,head,4.1,ink,True)
    for i,s in enumerate(body):txt(x+16,y+7+i*5.4,s,3.4)
step(18,45,'01','Prepare the printed parts',['Identify two plates, one base, the 19 mm extended torso and the V3 top.','Remove loose material from the lips, slots and holes. Check the suspension','loops for cracks. Disconnect power before routing wires or fitting hardware.'])
step(18,82,'02','Dry-fit the motor ends',['Place each plate flat against its end seat with the straight edge up. Align','the two upper holes with the base and the central opening with the axle.','Secure both plates with the verified hardware. See sheets 03 and 08.'])
step(18,119,'03','Seat the torso',['Orient the USB opening toward −Y and the switch toward +Y. Align the lower','4 mm lip with the base recess. Install internal components while accessible.','Guide wires clear of both tabs and the lip before bringing the faces together.'])
step(18,156,'04','Fasten the lower seam',['Pass a screw through each external tab pair. Fit the nut below the joint as','shown in the V1 photographs. Tighten evenly by hand. Stop if a tab bends','or the seam needs screw force to close.'])
step(18,193,'05','Fit the top',['Guide the 3 mm upper lip into the 3.5 mm socket. Check the wiring, then','install both external screws and nuts. Confirm that the USB plug and switch','remain accessible. Reverse this sequence to service the torso.'])
step(18,230,'06','Inspect before powering up',['Check plate seating, all eight chassis fastening positions, free axle motion','and clearance from wires. Verify the suspension separately at low height','with a backup restraint before attempting powered balance tests.'])
line(226,35,226,256,faint,.25)
front(317,189,.65,10)
title(317,213,'ASSEMBLY ORDER   /   SCHEMATIC')
note(244,232,'SCOPE',['Suggested mechanical sequence. Electronics and motor fit are outside','the verified chassis model. No torque or load rating has been specified.'])
end()
c.save()
reader=PdfReader(str(pdf))
assert len(reader.pages)==9
for i,page in enumerate(reader.pages,1):
    writer=PdfWriter();writer.add_page(page)
    writer.write(str(D/f'V1-{i:02}.pdf'))
