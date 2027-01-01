"""Dimension the B2 Rev 13 projections. All positions and text heights are in mm."""
from pathlib import Path
import sys
from schedule import sheets
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'common/drawing'))
from sheet import *
c=configure('V2',sys.argv[2],sys.argv[1],'Self-balancing robot | B2 Rev 13 | Engineering B')
from sheet import G

def start(n,scale):
    name=sheets[n-1]
    svg.clear()
    c.setLineJoin(1)
    code=f'V2-{n:02}'
    c.bookmarkPage(code)
    c.addOutlineEntry(name,code)
    rect(8,8,404,281,grey)
    txt(15,20,name,6.6,ink,True)
    txt(405,19,'V2   /   SELF-BALANCING ROBOT      •      '+code,3.6,teal,True,'end')
    for y in (26,268):line(8,y,412,y,grey,.32)
    for x,s,t in [(15,'DESIGN BASIS','B2 Rev 13'),(87,'PROJECTION','Third angle'),(138,'UNITS','mm   •   kg'),(181,'SCALE AT A3',scale),(248,'STATUS','Prototype   /   Nominal'),(319,'REVISION','B'),(365,'SHEET',f'{n:02}   /   13')]:
        if x!=15:line(x-6,268,x-6,289,faint,.2)
        txt(x,275,s,2.65,grey,True)
        txt(x,283,t,3.6,ink,True)

def detail(key,x,y,k,w,h,label,cut=False):
    """Place true-size views by their geometric center, with overall dimensions."""
    a,b=zip(*(p for q in G[key] for p in q))
    u=x-k*(min(a)+max(a))/2
    v=y+k*(min(b)+max(b))/2
    view(key,u,v,k,blue if cut else None,w=.32)
    left,right=u+k*min(a),u+k*max(a)
    top,bottom=v-k*max(b),v-k*min(b)
    # Circular silhouettes are discretized. Guard the nominal callouts against CAD drift.
    for nominal,actual in ((w,max(a)-min(a)),(h,max(b)-min(b))):
        if nominal and abs(float(nominal.lstrip('Ø'))-actual)>.04:
            raise ValueError(f'{key} nominal {nominal} differs from projected span {actual:.3f}')
    if w:dim(left,right,top,top-10,w)
    if h:vert(top,bottom,left,left-11,h)
    if label:title(x,bottom+9,label)
    return lambda a,b:(u+k*a,v-k*b)

def block(y,head,rows):
    note(292,y,head,rows)

def divider():
    line(283,34,283,259,faint,.22)

start(1,'3:4   /   ISO  1:2')
detail('outerF',102,144,.75,'173.7','235','FRONT   /   +X')
detail('outerL',218,144,.75,'70',None,'LEFT   /   +Y')
line(28,205.875,253,205.875,grey,.2,dash=True)
line(26,232.125,257,232.125,grey,.27)
vert(205.875,232.125,244.25,260,'35')
detail('outerI',340,106,.5,None,None,'EXTERIOR   /   1:2')
block(197,'ASSEMBLY DATUM',['Origin at the midpoint of the wheel axle.','+X forward, +Y left, +Z up. Ground plane Z = −35.','Wheel Ø70. Envelope excludes cable keep-outs.'])
block(232,'DRAWING BASIS',['Print at actual size on A3. Use CAD for profiles.','External views omit internal parts and loose hardware.','No production tolerances or load ratings assigned.'])
end(1)

start(2,'1:2   /   EXPLODED')
# Translation only. Keep the same axonometric orientation for all printed parts.
for i,x,y,dx,dy in [(1,135,223,-54,12),(2,207,227,24,0),(3,63,207,-22,0),
                    (4,130,141,-53,7),(5,224,153,40,14),(6,44,129,-19,-29),
                    (7,192,104,22,-6),(8,56,82,-21,-4),(9,130,65,-51,-14),(10,221,61,42,-10),(11,215,198,42,8)]:
    iso(str(i)+'I',x,y,.5)
    X,Y=x+dx,y+dy
    line(x,y,X,Y,teal,.21)
    path([(X+5*math.cos(j*math.pi/16),Y+5*math.sin(j*math.pi/16)) for j in range(33)],teal,.3,white)
    mid(X,Y+1.25,f'{i:02}',3.6,teal,True)
table(279,38,[17,67,16,24],[['ID','Printed item','Qty','Sheet']]+[
    [f'{i:02}',name,'1',f'{p:02}'] for i,(name,p) in enumerate([
    ('Motor tub',3),('Left motor plate',4),('Right motor plate',4),('Middle frame',5),
    ('Middle cover',6),('Electronics tray',7),('Rocker keeper',8),('Bluetooth bridge',8),
    ('Battery crown',9),('Battery hatch',10),('Motor retainer',13)],1)]+[['OPT','IMU ring','2','07']],9)
note(279,166,'PURCHASED COMPONENTS',[
    '2 gearmotors with encoders, 2 hubs and 2 wheels.',
    '1 RedBoard, motor shield, IMU and HC-05 module each.',
    '1 rocker switch, 1 pack with harness and 2 straps.',
    'Provide wiring. Add foam if wanted. See sheet 11 for fixings.'])
note(279,208,'PRINT SET',[
    'Item numbers match the STL manifest. Print one of each',
    'numbered item. The optional ring mesh needs two copies.',
    'Install 09 and 10 together. No support material is shown.'])
end(2)

start(3,'AS SHOWN')
divider()
detail('1F',154,95,1.5,'136','67','FRONT   /   3:2')
detail('1L',77,212,1,'48',None,'LEFT   /   1:1')
detail('saddle',165,212,1.3,'48',None,'SECTION Y = 24   /   13:10',True)
detail('gusset',241,208,1.3,'48',None,'GUSSET Y = 52.7   /   13:10',True)
detail('1I',347,85,.85,None,None,'TUB   /   17:20')
block(158,'DRIVE INTERFACE',['Axle at X = 0, Z = 0. End passage Ø26.6.','Plate bearings at Y = ±65. See sheet 04.','Header slots are handed. Check both plugs.'])
block(194,'SADDLE SECTION',['Centers at Y = ±24, width 10, split at Z = 0.','R12.5 seat, 0.3 around the motor can.','Side nut slots 5.8 × 2.8. Cap on sheet 13.'])
block(231,'UPPER JOINT',['Seam Z = 38. Tongue holes at Z = 45.','Gussets at |Y| = 50.7 to 54.7 brace the tongues.'])
end(3)

start(4,'AS SHOWN')
for x,key,side in [(94,'2L','02   LEFT   /   +Y'),(257,'3R','03   RIGHT   /   −Y')]:
    pt=detail(key,x,102,3,'44','37',side+'   /   3:1')
    for a,b in [(0,0),(0,8.5),(0,-8.5),(-16,16),(16,16)]:center(*pt(a,b),3)
    a,b=pt(-16,16)
    dim(a,a+96,b,b+16,'32')
detail('2F',361,102,3,'2.5',None,'EDGE   /   3:1')
table(21,186,[58,38,40,45],[['Pattern per plate','X','Z','Through bore'],['Shaft','0','0','Ø10'],['Motor (2)','0','±8.5','Ø3.6'],['Tub (2)','±16','16','Ø3.6']],12)
note(21,249,'DATUM',['Coordinates from the shaft axis. Top Z = 22, lower edge Z = −15.'])
note(231,191,'INSTALLATION',['02 = EndPlate001 at +Y. 03 = EndPlate at −Y.','Use M3 × 8 at the motor and M3 × 12 at the tub.','Nominal gearbox engagement 5.5. Keep the hub clear of the heads.'])
note(231,230,'DRV-01   /   ACCESS TEST',['Seat each nut with the motor installed. Test an Ø8 × 12 tool with 12 offset.','Start, tighten and remove all four fixings without trimming. Check tire travel.'])
end(4)

start(5,'AS SHOWN')
divider()
detail('4F',123,128,1.25,'136','118','FRONT   /   5:4')
detail('4L',240,128,1.25,'34',None,'LEFT   /   5:4')
detail('4I',347,103,.85,None,None,'FRAME   /   17:20')
note(26,229,'MODULE INTERFACES',['Base seam Z = 38. Crown seam Z = 142. The upper tongues extend to Z = 156.',
    'Tray locators at (Y, Z) = (−44, 92) and (44, 86). Pin Ø4. Match to sheet 07.',
    'Keep the front opening clear for withdrawal along +X. See the clamp schedule on sheet 11.'])
block(193,'SWITCH SIDE   /   +Y',['Center X = −0.5, Z = 99. Passage 13.2 × 19.8.',
    'Bezel seat 16 × 22. Keeper recess 18.4 × 43.6, R3.4.',
    'Two Ø3.6 holes, 34 apart. See sheet 08.'])
block(235,'USB SIDE   /   −Y',['Check plug engagement and finger access','with the cover seated.'])
end(5)

start(6,'AS SHOWN')
divider()
detail('5F',112,108,1,'136','103.4','FRONT   /   1:1')
detail('5L',235,108,1,'17',None,'EDGE   /   1:1')
detail('key',148,219,1.3,'136',None,'SECTION Z = 85   /   COVER AND FRAME   /   13:10',True)
detail('5I',348,99,.95,None,None,'COVER   /   19:20')
block(188,'ONE PRINTED SOLID',['Fuse SeatedCover and FlushField for export.',
    'The front field spans 90 × 92. Face X = 26.',
    '0.3 gap at the top and bottom edges.'])
block(225,'REMOVAL',['Release four cover clamps. Pull along +X.',
    'Keep keys aligned. The tray remains fastened.',
    'Do not release the structural seams.'])
end(6)

start(7,'AS SHOWN')
p=detail('6F',126,119,1.75,'105','84.5','FRONT   /   7:4')
for y,z in [(-35,61),(14,61),(-10,135.5),(20.5,68.5),(44.5,68.5),(-44,92),(44,86)]:
    center(*p(y,z),2.8)
detail('12F',272,69,10,'Ø4',None,'RING   /   10:1')
detail('12L',323,69,10,'1',None,'EDGE   /   10:1')
note(350,54,'OPTIONAL   ×2',['Bore Ø2.7','Wall 0.65','Check insulation','and nut overlap.'])
table(242,118,[53,57,53],[['Axis group','Y','Z'],['Tray Ø3.6','−35, 14','61'],['Tray Ø3.6','−10','135.5'],['Locator Ø4.5','−44','92'],['Slot 6.5 × 4.5','44','86'],['Radio Ø3.6','20.5, 44.5','68.5']],11)
table(21,218,[70,82,79],[['Post bores Ø2.8','Y','Z'],['RedBoard (4)','−33.26 / −34.53 / 17.54 / 17.54','127.938 / 79.678 / 112.698 / 84.758'],['IMU (2)','28.721 / 44.279','132.239']],12)
note(261,211,'INSTALLATION',['Face X = −12. Plate thickness 3. Attach posts from rear.',
    'Verify IMU plug travel and switch clearance with the actual leads.',
    'Tray pulls forward along +X. Disconnect the harness first.'])
end(7)

start(8,'AS SHOWN')
pt=detail('7L',76,118,3,'17.6','42.8','07   KEEPER   /   3:1')
for z in (82,116):center(*pt(.5,z),3)
vert(67,169,102.4,114,'34')
detail('7F',144,118,3,'2',None,'EDGE   /   3:1')
pt=detail('8F',265,112,4,'32.2','24.6',None)
for y in (20.5,44.5):center(*pt(y,68.5),4)
a,b=pt(20.5,68.5)
dim(a,a+96,b,b+23,'24')
title(265,181,'08   BRIDGE   /   4:1')
detail('8L',372,112,4,'5.2',None,'EDGE   /   4:1')
line(177,34,177,258,faint,.2)
note(23,211,'KEEPER   /   FRAME COUPON',['2 × Ø3.6 at X = −0.5 and Z = 82, 116. Outside R3.',
    'Center opening 10.8 × 16.2. Chamfer 1.3 faces outward.',
    'Insert switch from +Y with O toward wheels. Test both stops.',
    'Check actual bezel fit before tightening M3 × 16 screws.'])
note(193,211,'BRIDGE   /   TRAY COUPON',['2 × Ø3.6 at Z = 68.5. Anchor bosses R4.1. See tray coordinates on sheet 07.',
    'Seat the 16 × 38 carrier with pins down. Keep the bridge off the antenna.',
    'Fit M3 × 12 screws from rear. Check solder tails, unplugging and board bow.',
    'Nominal module clearance 0.4. Test the radio again with both covers installed.'])
end(8)

start(9,'AS SHOWN')
detail('9F',135,92,1.5,'136','58','FRONT   /   3:2')
detail('bay',333,102,1.75,'48','58','SECTION Y = 0   /   PACK SEATED   /   7:4',True)
detail('9P',134,210,1.5,'136','48','TOP   /   3:2')
block(183,'PACK BAY',['Main cavity 42 × 106 × 41. Pack seats on ribs at Z = 147.5.',
    'Strap stations at Y = ±10 and ±30. Use the outer pair.',
    'Use an inert 20 × 77 × 33 pack for fit checks.'])
block(210,'RAIL AND NUT SLOTS',['Front rail 8 × 5, Z = 142 to 147.',
    'Four side slots, 5.8 × 2.6, for loose M3 nuts.'])
block(234,'SUSPENSION',['Bar centers Y = ±32. Bar Ø7.5 at Z = 195.75.',
    'Inspect layer direction, bar roots and strap passages.',
    'No load capacity has been established.'])
end(9)

start(10,'AS SHOWN')
detail('10F',136,85,1.5,'136','39.4','HATCH FRONT   /   3:2')
detail('10L',330,85,1.5,'14',None,'HATCH EDGE   /   3:2')
line(18,136,402,136,faint,.2)
pt=detail('split',147,205,1.65,None,None,'SECTION Z = 144.5   /   +X UP   /   33:20',True)
a,b=pt(-53,18)
dim(a,a+106*1.65,b,153,'106')
a,b=pt(53,18)
vert(b,b+13*1.65,a,274,'13')
# The crown closes around the port here, so show the opening as clear.
for q in G['split']:
    if abs(max(p[0] for p in q)-min(p[0] for p in q)-106)<.01:path([pt(*p) for p in q],ink,.32,white)
block(157,'09 + 10   /   MATCHED PAIR',['The crown surrounds the port. Hatch gap 0.3 top and bottom.',
    'Opening X = 5 to 18 and Y = −53 to +53.',
    'Use the current crown and hatch together.'])
block(199,'PORT CHECK',['Sweep the footprint from Z = 135 to 147.5.',
    'Exclude the FromPack cable. Straps cross the rear 1.5.',
    'Inspect rail stiffness, edge quality and lead bends.',
    'Slide the hatch without trapping the harness.'])
end(10)

start(11,'SECTIONS  1:1')
table(18,39,[54,24,58,80,54],[['Joint','Qty','Screw','Axis centers','Approach'],
    ['Wheel to hub','4','4-40 × 3/8','X, Z ±4.49','Both ends'],
    ['Hub to shaft','2','4-40 × 3/16 set','Y ±75, on flat','Radial'],
    ['Motor retainer','4','M3 × 12','X ±17, Y ±24','Top'],
    ['Motor to plate','4','M3 × 8','X 0, Z ±8.5','Both ends'],
    ['Plate to tub','4','M3 × 12','X ±16, Z 16','Both ends'],
    ['Lower seam','2','M3 × 16','Y ±61.5, Z 45','Front'],
    ['Upper seam','2','M3 × 16','Y ±61.5, Z 150','Front'],
    ['Cover','4','M3 × 12','Y ±61.5, Z 61 and 131','Front'],
    ['Battery hatch','2','M3 × 12','Y ±61.5, Z 167','Front'],
    ['Tray to frame','3','M3 × 16','Sheet 07','Rear'],
    ['Board posts','6','M2.5 × 6','Sheet 07','Rear'],
    ['Keeper','2','M3 × 16','X −0.5, Z 82 and 116','Left'],
    ['Bridge','2','M3 × 12','Sheet 07','Rear']],8.6)
detail('seam',357,143,1,None,None,'Y = 61.5   /   SHELL SECTION',True)
detail('plate',95,201,1,None,None,'Z = 16   /   PLATE FASTENER AT +Y',True)
note(182,172,'M3 STACKS   /   NOMINAL',['Use loose nuts, 5.5 across flats × 2.4 thick.',
    'Add two Ø7 × 0.5 washers per cover, lower seam, tray,',
    'keeper or bridge screw. No washers at the hatch, upper seam,',
    'plate or retainer. Confirm 4-40 lengths against the hubs.'])
note(182,218,'INSPECTION',['Check nut seating, thread engagement and removal.',
    'Verify actual heads and driver paths before printing.',
    'No torque or thread specification beyond nominal size.'])
end(11)

start(12,'OPEN VIEW  4:5')
for i,(heading,rows) in enumerate([
    ('Print the local interfaces',['Check the four coupon files at 100% scale. Fit the rocker and bridge.',
        'Record flange play, connector access and board bow.']),
    ('Install both drives',['Load the retainer nuts, then fit motors, end plates and the cap from above.',
        'Check encoder exits, hub seating and free wheel rotation.']),
    ('Join the modules',['Seat the keyed joints at Z = 38 and 142. Check tool access from the front.',
        'Test the switch before inserting the populated tray.']),
    ('Fit the electronics',['Use rear tray fixings. Check USB access, IMU orientation and lead clearance.',
        'Arduino fixing and reset access remain open.']),
    ('Fit an inert pack',['Strap both ends. Load the hatch nuts from the sides. Verify the matched cable opening on sheet 10.',
        'Check for abrasion, pinching and movement with the hatch seated.']),
    ('Repeat service trials',['With power disconnected, remove each cover independently. Park leads',
        'before pulling the tray. Log three cycles per task and inspect for damage.'])]):
    y=43+i*36
    rect(18,y-6,12,9,teal,teal)
    mid(24,y+.35,f'{i+1:02}',3.6,white,True)
    note(36,y,heading,rows)
line(218,35,218,258,faint,.25)
detail('open',315,133,.8,None,None,'OPEN SHELL AND TRAY   /   4:5')
mid(315,253,'Record measured results in the prototype log before release.',3.2,grey)
end(12)

start(13,'AS SHOWN')
divider()
pt=detail('11P',98,146,2.5,'58','41.2',None)
for y in (-24,24):
    for x in (-17,17):center(*pt(-y,x),4)
a,b=pt(-24,-17)
dim(a,a+48*2.5,b,b+22,'48')
title(98,220,'TOP   /   5:2')
a,b=pt(24,17)
vert(b,b+34*2.5,a,182,'34')
detail('11R',235,70,2,'41.2','15.7','END   /   2:1')
detail('saddle',235,152,1.7,None,None,'SECTION Y = 24   /   17:10',True)
detail('11I',346,82,1.5,None,None,'RETAINER   /   3:2')
note(191,214,'CLAMP STACK',['Head seat Z = 3.8. Split Z = 0. Nut face Z = −5.',
    'Use M3 × 12 screws. Projection past the nut 0.8.'])
block(147,'RETENTION',['One cap holds both motors at Y = ±24.','R12.5 bore leaves 0.3 around each motor can.','The face screws still locate the shafts.'])
block(184,'INSTALLATION',['Slide four nuts into the saddle slots first.','Fit motors and plates, connect the encoders,','then lower the cap and drive from above.'])
block(221,'LIMITS',['Heads sit below the 6 high feet.','Top Z = 15.7. The middle frame starts at Z = 38.','Print feet down. Check the arch underside.'])
end(13)
finish(len(sheets))
