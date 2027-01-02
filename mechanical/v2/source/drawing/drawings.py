"""Dimension the A1-E projections. All positions and text heights are in mm."""
from pathlib import Path
import sys
from schedule import sheets
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'common/drawing'))
from sheet import *
c=configure('V2',sys.argv[2],sys.argv[1],'Self-balancing robot | A1-E | Engineering drawings')
from sheet import G

# Check installed fastener axes before issuing the nominal joint schedule.
assert set(map(tuple,G['Clamps'])) == {(y,z) for y in (-61.5,61.5) for z in (61,166)}
assert set(map(tuple,G['CrownBolts'])) == {(y,z) for y in (-61.5,61.5) for z in (185,202)}
assert G['KeeperBolts'] == [[26.8,84],[51.2,84]]
assert G['PackLimit'] == [[0,201.5]]
assert len(G['ControlScrews']) == 4 and len(G['ShieldScrews']) == 3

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
    for x,s,t in [(15,'DESIGN BASIS','A1-E'),(87,'PROJECTION','As labelled'),(138,'UNITS','mm'),(181,'SCALE AT A3',scale),(248,'STATUS','Prototype   /   Nominal'),(319,'ISSUE','05'),(365,'SHEET',f'{n:02}   /   13')]:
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
detail('outerF',102,144,.75,'173.7','270','FRONT   /   +X')
detail('outerL',218,144,.75,'70',None,'LEFT   /   +Y')
line(28,219,253,219,grey,.2,dash=True)
line(26,245.25,257,245.25,grey,.27)
vert(219,245.25,244.25,260,'35')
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
    ('Middle cover',6),('Regulator bridge',7),('Rocker keeper',8),('Bluetooth bridge',8),
    ('Battery crown',9),('Battery hatch',10),('Motor retainer',13)],1)],9)
note(279,166,'PURCHASED COMPONENTS',[
    '2 gearmotors with encoders, 2 hubs and 2 wheels.',
    'FRDM-K64F, AGM01, Adafruit motor shield and HC-05.',
    '1 rocker switch, 1 pack with harness and 2 straps.',
    'Pololu regulator, fuse and VM capacitor. Fixings on sheet 11.'])
note(279,208,'PRINT SET',[
    'Item numbers match the STL manifest. Print one of each',
    'numbered item. Fit samples are separate from this list.',
    'Install 09 and 10 together. No support material is shown.'])
end(2)

start(3,'AS SHOWN')
divider()
detail('1F',154,95,1.5,'136','67','FRONT   /   3:2')
detail('1L',77,212,1,'48',None,'LEFT   /   1:1')
detail('saddle',165,212,1.3,'48',None,'SECTION Y = 24   /   13:10',True)
detail('gusset',241,208,1.3,'48',None,'GUSSET Y = 52.7   /   13:10',True)
detail('1I',347,85,.85,None,None,'TUB   /   17:20')
block(142,'DRIVE INTERFACE',['Axle at X = 0, Z = 0. End passage Ø26.6.','Plate bearings at Y = ±65. See sheet 04.','Centered 20 wide slots. Check both plugs.'])
block(173,'SADDLE SECTION',['Centers at Y = ±24, width 10, split at Z = 0.','R12.5 seat, 0.3 around the motor can.','Side nut slots 5.8 × 2.8. Cap on sheet 13.'])
block(205,'LOWER PROFILE',['Drive body X = ±24. Floor Z = −16. Both edges R10.',
    'Straight 3 thick walls. Axle and tongue center X = 0.',
    'Width increases from 130 to 136 above the plates.'])
block(236,'UPPER JOINT',['Seam Z = 38. Tongue holes at Z = 45.', 'X = ±24. Width 136 with R8 plan corners.','Gussets at |Y| = 51 to 54.7 brace the tongues.'])
end(3)

start(4,'AS SHOWN')
for x,key,side in [(85,'2L','02   LEFT   /   +Y'),(222,'3R','03   RIGHT   /   −Y')]:
    pt=detail(key,x,102,2.5,'45','36.5',side+'   /   5:2')
    for a,b in [(0,0),(0,8.5),(0,-8.5),(-16,16),(16,16)]:center(*pt(a,b),3)
    a,b=pt(-16,16)
    dim(a,a+80,b,b+14,'32')
detail('2F',300,102,2.5,'2.5',None,'EDGE   /   5:2')
detail('driveEnd',362,102,1.5,None,None,'01 + 02 FITTED   /   3:2')
table(21,186,[58,38,40,45],[['Pattern per plate','X','Z','Through bore'],['Shaft','0','0','Ø10'],['Motor (2)','0','±8.5','Ø3.6'],['Tub (2)','±16','16','Ø3.6']],12)
note(21,249,'DATUM',['Shaft origin. Top Z = 22, bottom Z = −14.5. Top R6, bottom R8.5.'])
note(231,191,'INSTALLATION',['02 at +Y and 03 at −Y. Both plates follow the tub with a 1.5 inset.','Use M3 × 8 at the motor and M3 × 12 at the tub.','Nominal gearbox engagement 5.5. Keep the hub clear of the heads.'])
note(231,230,'DRV-01   /   ACCESS TEST',['Seat each nut with the motor installed. Test an Ø8 × 12 tool with 12 offset.','Start, tighten and remove all four fixings without trimming. Check tire travel.'])
end(4)

start(5,'AS SHOWN')
divider()
detail('4F',123,130,1.15,'136','153','FRONT   /   23:20')
detail('4L',240,130,1.15,'34',None,'LEFT   /   23:20')
detail('4I',347,105,.8,None,None,'FRAME   /   4:5')
note(26,236,'MODULE INTERFACES',['Base seam Z = 38. Crown seam Z = 177. The upper keys extend to Z = 191.',
    'Seam span 139. See sheet 07 for the seven post centers and sheet 08 for the radio mounts.',
    'Use issue 04 parts 01 and 04 together. The 5.8 wide lower slots receive the 5.5 wide tongues.'])
block(193,'SWITCH SIDE   /   +Y',['Center X = −2.5, Z = 134. Passage 13.2 × 19.8.',
    'Bezel seat 16 × 22. Keeper recess 18.4 × 43.6, R3.4.',
    'Two Ø3.6 holes, 34 apart. See sheet 08.'])
block(235,'USB SIDE   /   −Y',['J26 open. J22 blocked. Check the plug with the door seated.','Inspect J13 clearance inside the blind recess.'])
end(5)

start(6,'AS SHOWN')
divider()
detail('5F',112,110,1,'136','138.4','FRONT   /   1:1')
detail('5L',235,110,1,'22',None,'EDGE   /   1:1')
detail('key',148,225,1,None,None,'SECTION Z = 85   /   COVER AND FRAME   /   1:1',True)
detail('5I',348,104,.8,None,None,'COVER   /   4:5')
block(188,'ONE PRINTED SOLID',['Front face X = 29. Rear key limit X = 7.',
    'Four clamps at Y = ±61.5 and Z = 61, 166.',
    '0.3 gap at the top and bottom edges.'])
block(225,'REMOVAL',['Release four cover clamps. Pull along +X.',
    'Keep keys aligned. Boards stay on the frame.',
    'Do not release the structural seams.'])
end(6)

start(7,'AS SHOWN')
detail('6P',97,94,10,'14.6','8.7','TOP   /   10:1')
detail('6F',97,209,10,'14.6','5','FRONT   /   10:1')
detail('6I',221,83,4,None,None,'BRIDGE   /   4:1')
line(265,34,265,259,faint,.22)
table(274,43,[52,37,37],[['Post axes','Y','Z']]+[
    [label,f'{y:.3f}',f'{z:.3f}']
    for key,label in [('ControlScrews','FRDM-K64F'),('ShieldScrews','Adafruit shield')]
    for y,z in G[key]],12)
note(274,159,'BOARD STACK   /   04',[
    'Coordinates from axle midpoint, viewed from +X.',
    'Fit seven M2.5 posts with 5 mm bodies and rear studs.',
    'Use M2.5 × 5 screws and Ø4.5 × 0.25 insulating washers.',
    'Install AGM01 on the K64F headers after fastening the PCB.'])
note(274,206,'SHIELD ORIENTATION',[
    'Rotate 180° with VM up and motor exits toward the radio.',
    'Remove both servo headers. Inspect the former pads.',
    'Nominal washer clearance to copper is only 0.21.',
    'Check insulation and screw play on the actual board.'])
note(183,149,'U1   /   06',[
    'Center the bridge at Y = 43,',
    'Z = 116. Feet seat at X = −21.',
    'Web 2 thick. Legs 1.1 wide.',
    'Leave 0.5 at each end.',
    'Check 0.16 PCB depth play.'])
note(183,207,'RETENTION',[
    'Fit pins up toward the door.',
    'Pass a 3 wide tie through',
    'the paired slots on 04.',
    'Keep the lock at the rear.'])
end(7)

start(8,'AS SHOWN')
pt=detail('7L',76,118,3,'17.6','42.8','07   KEEPER   /   3:1')
for z in (117,151):center(*pt(2.5,z),3)
vert(67,169,102.4,114,'34')
detail('7F',144,118,3,'2',None,'EDGE   /   3:1')
pt=detail('8F',265,112,4,'31.27','21.72',None)
for y,z in G['KeeperBolts']:center(*pt(y,z),4)
a,b=pt(26.8,84)
dim(a,a+24.4*4,b,b-40,'24.4')
title(265,181,'08   BRIDGE   /   4:1')
detail('8L',372,112,4,'9.8',None,'EDGE   /   4:1')
line(177,34,177,258,faint,.2)
note(23,211,'KEEPER   /   SWITCH SIDE',['2 × Ø3.6 at X = −2.5 and Z = 117, 151. Outside R3.',
    'Center opening 10.8 × 16.2. Chamfer 1.3 faces outward.',
    'Insert switch from +Y with O toward wheels. Test both stops.',
    'Check actual bezel fit before tightening M3 × 16 screws.'])
note(193,211,'BRIDGE   /   RADIO SEAT',[
    'Bores Ø3.44 at Y = 26.8 and 51.2, Z = 84. Head relief Ø6.12. Outer foot trimmed at Y = 54.35.',
    'Seat the HC-05 pins up. Install M3 × 12 screws from the front with rear nuts.',
    'Check the 7 mm unplug stroke against U1. Remove U1 first if the housing fouls.',
    'Verify the lips bear on the PCB margins and clear the antenna.'])
end(8)

start(9,'AS SHOWN')
detail('9F',135,92,1.5,'136','58','FRONT   /   3:2')
detail('bay',333,102,1.75,'48','58','SECTION Y = 0   /   PACK ENVELOPE   /   7:4',True)
detail('9P',134,210,1.5,'136','48','TOP   /   3:2')
block(183,'REV E   /   BARE PACK LIMIT',[
    '20 × 77 × 38 in X, Y, Z. Base at Z = 182.5.',
    'Flat floor Z = 180. Width 106. No end stops.',
    'Fit foam around an inert pack. Keep leads clear.'])
block(211,'RETENTION',['Two 12 wide straps at Y = ±10. Park both clear',
    'of the +X withdrawal path before removing the pack.'])
block(234,'SUSPENSION',['Bar centers Y = ±32. Bar Ø7.5 at Z = 230.75.',
    'Inspect layer direction, bar roots and strap passages.',
    'No load capacity has been established.'])
end(9)

start(10,'AS SHOWN')
detail('10F',136,85,1.5,'136','39.4','HATCH FRONT   /   3:2')
detail('10L',330,85,1.5,'14',None,'HATCH EDGE   /   3:2')
line(18,136,402,136,faint,.2)
pt=detail('split',147,205,1.65,None,None,'SECTION Z = 179.5   /   +X UP   /   33:20',True)
a,b=pt(-53,16)
dim(a,a+106*1.65,b,153,'106')
a,b=pt(53,16)
vert(b,b+13*1.65,a,274,'13')
# The crown closes around the port here, so show the opening as clear.
for q in G['split']:
    if abs(max(p[0] for p in q)-min(p[0] for p in q)-106)<.01:path([pt(*p) for p in q],ink,.32,white)
block(157,'09 + 10   /   MATCHED PAIR',['The crown surrounds the port. Hatch gap 0.3 top and bottom.',
    'Opening X = 3 to 16 and Y = −53 to +53.',
    'Use the current crown and hatch together.'])
block(199,'PORT CHECK',['Sweep the footprint from Z = 170 to 182.5.',
    'Straps locally overlap the rear edge. Check lead clearance.',
    'Inspect rail stiffness, edge quality and lead bends.',
    'Slide the hatch without trapping the harness.'])
end(10)

start(11,'AS SHOWN')
table(18,39,[54,24,58,80,54],[['Joint','Qty','Screw','Axis centers','Approach'],
    ['Motor retainer','4','M3 × 12','X ±17, Y ±24','Top'],
    ['Motor to plate','4','M3 × 8','X 0, Z ±8.5','Both ends'],
    ['Plate to tub','4','M3 × 12','X ±16, Z 16','Both ends'],
    ['Lower seam','2','M3 × 16','Y ±61.5, Z 45','Front'],
    ['Upper seam','2','M3 × 16','Y ±61.5, Z 185','Front'],
    ['Cover','4','M3 × 12','Y ±61.5, Z 61 and 166','Front'],
    ['Battery hatch','2','M3 × 12','Y ±61.5, Z 202','Front'],
    ['Board posts','7','M2.5 × 5 + post','Sheet 07','Front'],
    ['Rocker keeper','2','M3 × 16','X −2.5, Z 117 and 151','+Y'],
    ['Radio bridge','2','M3 × 12','Y 26.8 and 51.2, Z 84','Front']],10)
detail('seam',357,141,.8,None,None,'Y = 61.5   /   SHELL SECTION   /   4:5',True)
detail('plate',95,201,1,None,None,'Z = 16   /   PLATE FASTENER AT +Y   /   1:1',True)
note(182,172,'M3 STACKS   /   NOMINAL',['22 nuts, 5.5 across flats × 2.4 thick.',
    'Use two Ø7 × 0.5 washers per door, lower seam and',
    'rocker screw. Total 16 washers. Check gearbox depth.',
    'Match hub and wheel fixings to the purchased drive.'])
note(182,218,'INSPECTION',['Check nut seating, thread engagement and removal.',
    'Load the upper USB-side door nut from the side.',
    'Verify actual heads and driver paths before printing.'])
end(11)

start(12,'OPEN VIEW  3:4')
for i,(heading,rows) in enumerate([
    ('Print the local interfaces',['Check the five fit samples at 100% scale. Fit the rocker and bridge.',
        'Record flange play, connector access and board bow.']),
    ('Install both drives',['Load the nuts. Slide motors in from the sides. Lower 11 as on sheet 13.',
        'Check encoder exits, hub seating and free wheel rotation.']),
    ('Join the modules',['Seat the keyed joints at Z = 38 and 177. Check tool access from the front.',
        'Install the rocker and keeper before fitting U1. Test both stops.']),
    ('Fit the electronics',['Pre-thread the supply tie. Fit K64F, AGM01, shield, C1 and HC-05.',
        'Add U1 and the vertical fuse at Y = 41.5, Z = 160. Check J26 access.']),
    ('Fit an inert pack',['Strap both ends. Load the hatch nuts from the sides. Verify the matched cable opening on sheet 10.',
        'Check for abrasion, pinching and movement with the hatch seated.']),
    ('Repeat service trials',['With power disconnected, remove each cover independently. Check',
        'jumper clearance. Log three cycles per task and inspect for damage.'])]):
    y=43+i*36
    rect(18,y-6,12,9,teal,teal)
    mid(24,y+.35,f'{i+1:02}',3.6,white,True)
    note(36,y,heading,rows)
line(218,35,218,258,faint,.25)
detail('open',315,141,.75,None,None,'OPEN SHELL AND BRIDGES   /   3:4')
mid(315,261,'Record measured results in the prototype log before release.',3.2,grey)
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
block(184,'INSTALLATION',['Slide four nuts into the saddle slots first.','Fit motors and plates. Connect the encoders.', 'Lower the cap straight down over both saddles.', 'Start all four screws and tighten evenly from above.'])
block(221,'LIMITS',['Heads sit below the 6 high feet.','Top Z = 15.7. The middle frame starts at Z = 38.','Print feet down. Check the arch underside.'])
end(13)
finish(len(sheets))
