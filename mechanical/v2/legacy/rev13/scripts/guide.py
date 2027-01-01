"""Picture-first assembly guide. Usage: guide.py <studio binary> <output.pdf> [cache folder] [pages]

Steps, part counts and motions come from guide_steps.py. Pictures are ray traced from the saved CAD.
"""
from guide_draw import *
from matplotlib.backends.backend_pdf import PdfPages

REAR = (-1,.55,.5)
FRONT_WALL = (17.5,-70,-13.4,20,140,80)    # Cutaway of the tub
every = lambda name:(name,None,None)
finished = [every(n) for n in PARTS]

def cover(fig):
    fig.text(.04,.915,'Self-balancing robot',fontsize=26,weight='bold',color=INK)
    fig.text(.042,.877,'Assembly guide  ·  V2 chassis, B2 Rev 13',fontsize=13,color=INK)
    im,_ = shot(finished,FRONT,(740,1240),1.03); picture(fig,[.03,.06,.37,.8],im)
    card(fig,.42,.075,.55,.875)
    fig.text(.44,.905,'Printed parts',fontsize=16,weight='bold',color=INK,zorder=6)
    names = ['MotorTub','EndPlate001','EndPlate','Frame','SeatedCover','RigidTray','BezelKeeper','RadioBridge','CrownFrame','BatteryFace','MotorRetainer','IMU ring']
    text = ['01 Motor tub','02 Left motor plate','03 Right motor plate','04 Middle frame','05 Middle cover','06 Electronics tray','07 Switch keeper',
            '08 Bluetooth bridge','09 Battery crown','10 Battery hatch','11 Motor retainer','IMU ring (optional)']
    for i,(k,t) in enumerate(zip(names,text)):
        x,y = .43+.133*(i%4),.655-.27*(i//4)
        s = {'EndPlate001':.6,'EndPlate':.6,'BezelKeeper':.6,'RadioBridge':.6,'IMU ring':.22,'MotorRetainer':.8}.get(k,1)
        w,h = .125*s,.19*s
        im = thumb(k) if k!='EndPlate' else shot([every('EndPlate')],(.55,-1,.4),(560,520),1.04)[0]
        picture(fig,[x+(.125-w)/2,y+.03+(.19-h)/2,w,h],im)
        fig.text(x+.0625,y+.012,f"{2 if k=='IMU ring' else 1}×",fontsize=13,weight='bold',ha='center',color=INK,zorder=6)
        fig.text(x+.0625,y-.012,t,fontsize=9.5,ha='center',color=INK,zorder=6)

def parts(fig):
    card(fig,.03,.61,.94,.34)
    fig.text(.05,.91,'Electronics and drive',fontsize=16,weight='bold',color=INK,zorder=6)
    row = [('RedBoard','RedBoard'),('MotorShield','Motor shield'),('IMU','IMU board'),('Bluetooth','HC-05 Bluetooth'),('Rocker','Rocker switch'),
           ('Battery','Battery pack'),('Gearmotor','Gearmotor, encoder'),('Hub','Wheel hub'),('Wheel','Wheel'),('Strap','Battery strap')]
    for i,(k,t) in enumerate(row):
        x = .037+.0925*i; s = {'IMU':.65,'Rocker':.7,'Hub':.5,'Bluetooth':.8}.get(k,1); w,h = .086*s,.15*s
        picture(fig,[x+(.0925-w)/2,.695+(.17-h)/2,w,h],thumb(k))
        fig.text(x+.046,.665,f'{TOTAL[k]}×',fontsize=13,weight='bold',ha='center',color=INK,zorder=6)
        fig.text(x+.046,.638,t,fontsize=8.6,ha='center',color=INK,zorder=6)
    card(fig,.03,.075,.66,.51)
    fig.text(.05,.543,'Hardware',fontsize=16,weight='bold',color=INK,zorder=6)
    fig.text(.67,.546,'Shown actual size when printed at 100%',fontsize=9.5,ha='right',color=INK,zorder=6)
    ax = fig.add_axes([0,0,1,1],zorder=5); ax.set(xlim=(0,279.4),ylim=(0,215.9)); ax.axis('off')
    def body(x,y,l,r,c='#8d979f'):
        ax.add_patch(Rectangle((x,y-r),l,2*r,fc=c,ec=INK,lw=1))
        for t in np.arange(.8,l,.8): ax.plot([x+t,x+t+.25],[y-r,y+r],c=INK,lw=.35)
    def size(x,y,l,text):
        for q in (x,x+l): ax.plot([q,q],[y-6.4,y-3],c=INK,lw=.6)
        ax.annotate('',(x,y-5.6),(x+l,y-5.6),arrowprops=dict(arrowstyle='<->',lw=.8,color=INK,shrinkA=0,shrinkB=0,mutation_scale=7))
        ax.text(x+l/2,y-9.8,text,ha='center',fontsize=9,color=INK)
    def screw(x,y,l,r,hr,hh,text,c='#59626b'):
        ax.add_patch(FancyBboxPatch((x,y-hr),hh,2*hr,boxstyle='round,pad=0,rounding_size=.7',fc=c,ec=INK,lw=1)); body(x+hh,y,l,r); size(x+hh,y,l,text)
    def nut(x,y,af,r):
        ax.add_patch(RegularPolygon((x,y),6,radius=af/3**.5,fc='#8d979f',ec=INK,lw=1)); ax.add_patch(Circle((x,y),r,fc='white',ec=INK,lw=1))
    X = [16,52,88,124,160]; Y1,Y2 = 96,49
    for x,l in zip(X,(8,12,16)): screw(x,Y1,l,1.5,2.85,1.8,f'{l} mm')
    nut(X[3]+4,Y1,5.5,1.5)
    ax.add_patch(Circle((X[4]+4,Y1),3.5,fc='#c3cbd1',ec=INK,lw=1)); ax.add_patch(Circle((X[4]+4,Y1),1.6,fc='white',ec=INK,lw=1))
    screw(X[0],Y2,6,1.25,2.25,2,'6 mm')
    ax.add_patch(Rectangle((X[1],Y2-2.15),5,4.3,fc='#d3a545',ec=INK,lw=1)); body(X[1]+5,Y2,5,1.25,'#d3a545'); size(X[1],Y2,5,'5 + 5 mm')
    b = PARTS['ArduinoNut'].BoundBox; nut(X[2]+4,Y2,b.YLength,1.25)
    screw(X[3],Y2,9.525,1.42,2.78,2,'3/8 in','#a9b3bb'); body(X[4],Y2,4.76,1.42); size(X[4],Y2,4.76,'3/16 in')
    labels = [('M3x8','M3 × 8 screw'),('M3x12','M3 × 12 screw'),('M3x16','M3 × 16 screw'),('M3 nut','M3 nut'),('M3 washer','M3 washer'),
              ('M2.5x6','M2.5 × 6 screw'),('Standoff','M2.5 standoff'),('M2.5 nut','M2.5 nut'),('4-40x3/8','4-40 pan head'),('Set screw','4-40 set screw')]
    for i,(k,t) in enumerate(labels):
        x,y = X[i%5],(Y1,Y2)[i//5]
        ax.text(x,y-18.5,f'{TOTAL[k]}×',fontsize=14,weight='bold',color=INK); ax.text(x,y-23.5,t,fontsize=9.5,color=INK)
    card(fig,.71,.305,.26,.28)
    fig.text(.73,.543,'Tools',fontsize=16,weight='bold',color=INK,zorder=6)
    for i,(a,t) in enumerate([('2 mm hex key','M3 screws'),('5.5 mm nut driver','M3 nuts. Barrel 8 mm wide or less'),('0.050 in hex key','hub set screws'),
                              ('Phillips driver','wheel screws'),('Small pliers','M2.5 nuts and screws')]):
        fig.text(.73,.503-.041*i,a,fontsize=10.5,weight='bold',color=INK,zorder=6); fig.text(.732,.4855-.041*i,t,fontsize=9,color=INK,zorder=6)
    card(fig,.71,.075,.26,.205,fc='#fff6cf')
    fig.text(.73,.243,'Wiring is not shown',fontsize=14,weight='bold',color=INK,zorder=6)
    fig.text(.73,.226,'Plug in the encoder leads before step 5.\nFinish all other wiring before step 21.\nKeep the battery unplugged until then.\n4-40 lengths are estimates. Check them\nagainst your hubs.',
             fontsize=10,va='top',color=INK,zorder=6,linespacing=1.35)

def p3(fig):
    x = step(fig,1,0,'Slide a nut into each slot, from the center out.')
    view(fig,[x+.02,.19,.42,.56],1,(1,.3,.85),[(1,'Ret',9),(2,'Ret',9)],{'MotorTub':FRONT_WALL})
    note(fig,x+.23,.175,'Front wall cut away')
    x = step(fig,2,1,'Screw a plate to each motor. The encoder plug\nand the two outer holes both face up.')
    view(fig,[x+.02,.19,.42,.56],2,(1,.75,.5),[(1,'End',12),(2,'End',12),(3,'LeftMotorHighHead',10),(3,'LeftMotorLowHead',10),(4,'RightMotorHighTip',7),(4,'RightMotorLowTip',7)])
def p4(fig):
    x = step(fig,3,0,'Slide one motor in from each end.')
    view(fig,[x+.015,.2,.43,.6],3,(1,.45,.6),[(0,'EndPlate',28),(1,'EndPlate',28)])
    x = step(fig,4,1,'Two screws and two nuts at each end.\nHold the nuts from inside the tub.')
    view(fig,[x+.015,.19,.43,.56],4,(1,.6,.95),[(0,'LeftPlateFrontHead',13),(0,'LeftPlateRearHead',13),(1,'RightPlateFrontShank',11),(1,'RightPlateRearShank',11),(2,'Left',9),(3,'Right',9)],{'MotorTub':FRONT_WALL})
    note(fig,x+.23,.175,'Front wall cut away')
def p5(fig):
    x = step(fig,5,0,'Plug in the encoder leads. Lower the retainer\nand tighten the four screws evenly.')
    view(fig,[x+.02,.18,.42,.58],5,(1,.5,.7),[(1,'Ret',12)],{'MotorTub':FRONT_WALL})
    x = step(fig,6,1,'Switch in from outside, O at the bottom.\nHold the nuts inside the frame.')
    view(fig,[x+.02,.18,.42,.57],6,(.8,1,.45),[(3,'BezelWasher',10),(1,'Rocker',14)])
def p6(fig):
    x = step(fig,7,0,'Lower the frame onto the tub. On each side,\none screw from the front and one nut behind.')
    view(fig,[x+.02,.2,.235,.56],7,FRONT,[(0,'Frame',30)],only=[0])
    view(fig,[x+.262,.25,.183,.3],7,(.45,1,.35),[(1,'Washer',18,left),(3,'Washer',9,left)],seat=[0],focus=((-1,66,45),88),head=8)
    x = step(fig,8,1,'Six standoffs on the front.\nScrews come through from behind.')
    view(fig,[x+.02,.19,.42,.56],8,(1,-.8,.5),[(1,'ArduinoPost',12),(1,'SensorPost',12)])
def p7(fig):
    x = step(fig,9,0,'RedBoard on the four left standoffs.\nThe other two are for the IMU.')
    view(fig,[x+.02,.19,.42,.56],9,(1,.5,.4),[(1,'Ard',14)])
    x = step(fig,10,1,'Press the shield straight onto the headers.')
    view(fig,[x+.02,.19,.42,.56],10,(1,.5,.4),[(0,'Motor',18)])
def p8(fig):
    x = step(fig,11,0,'IMU with chips out and pins down.\nThe optional rings go under the nuts.')
    view(fig,[x+.02,.19,.42,.56],11,(1,.6,.4),[(1,'Ins',12)])
    x = step(fig,12,1,'Pins down on the lower ledge. The bridge\nholds the board. Screws come from behind.')
    view(fig,[x+.02,.19,.42,.55],12,(1,.8,.4),[(4,'Radio',12),(1,'Radio',14)])
def p9(fig):
    x = step(fig,13,0,'Slide the tray in over the two rear pegs.')
    view(fig,[x+.02,.17,.42,.62],13,(1,.62,.45),[(0,'RigidTray',30)])
    x = step(fig,14,1,'Three screws from behind. At the front,\ntwo nuts go below the boards and one above.')
    view(fig,[x+.02,.37,.34,.41],14,(-1,.8,.4),[(0,'Washer',22)],only=[0,1])
    view(fig,[x+.24,.17,.2,.24],14,(1,.75,.5),[(2,'Washer',12,lambda c:c.z<100)],only=[2,3],focus=((0,-8,62),88),head=8)
def p10(fig):
    x = step(fig,15,0,'Lower the crown. On each side, slide a nut\ninto the slot, then fit the front screw.')
    view(fig,[x+.02,.2,.235,.56],15,FRONT,[(0,'Crown',30)],only=[0])
    view(fig,[x+.262,.25,.183,.3],15,(.7,1,.4),[(1,'Kit',13),(3,'Kit',22,left)],seat=[0],focus=((8,66,152),96),head=8)
    x = step(fig,16,1,'Shaft end flush with the outer face of the hub.\nTighten the set screw onto the flat.')
    view(fig,[x+.015,.2,.245,.56],16,(1,.8,.5),[(0,'Left',22)],only=[0,1])
    view(fig,[x+.268,.25,.177,.28],16,(.6,1,.75),[(2,'LeftSet',10)],seat=[0,1],focus=((0,72,8),62),head=9)
def open_strap(y):
    """A strap with its ends loose, for the pictures only."""
    path = [(42,186),(8,181.7),(-18,181.7),(-18,147),(8,147),(24,149),(42,140)]
    s = None
    for (a,b),(c,d) in zip(path,path[1:]):
        n = V(d-b,0,a-c); n.multiply(.6/n.Length)
        q = [V(a,y-6,b)+n,V(c,y-6,d)+n,V(c,y-6,d)-n,V(a,y-6,b)-n]
        t = Part.Face(Part.makePolygon(q+[q[0]])).extrude(V(0,12,0))
        s = t if s is None else s.fuse(t)
    return s.removeSplitter(),tint('Tie')
def p11(fig):
    x = step(fig,17,0,'Two screws per wheel.\nEach wheel must turn freely.')
    view(fig,[x+.02,.18,.42,.6],17,(.85,1,.4),[(2,'Left',20)])
    x = step(fig,18,1,'Pass a strap behind the bar near each end and\nforward between the floor ribs. Leave it open.')
    view(fig,[x+.02,.22,.42,.52],18,(1,.45,.35),only=[],base=['CrownFrame'],extra=['OpenStrap-30','OpenStrap30'])
    note(fig,x+.23,.2,'Only the crown is shown. The two middle slots take extra straps.')
def p12(fig):
    x = step(fig,19,0,'Slide the pack in, between the strap ends.\nClose both straps tight.')
    view(fig,[x+.015,.27,.26,.5],19,(1,.6,.45),[(0,'Battery',24)],hide=['Tie','Overlap'],extra=['OpenStrap-30','OpenStrap30'])
    view(fig,[x+.265,.18,.18,.19],19,(1,.45,.35),seat=[0],focus=((10,0,168),150))
    x = step(fig,20,1,'Slide a nut into each side slot.\nFit the hatch and two screws.')
    view(fig,[x+.02,.19,.42,.58],20,(.85,1,.45),[(0,'Bat',14),(1,'Kit',11),(3,'Kit',14)])
def p13(fig):
    x = step(fig,21,0,'Finish the wiring first. Four screws at the front,\nfour nuts in the pockets behind.')
    view(fig,[x+.015,.18,.43,.58],21,(.75,1,.4),[(1,'Washer',14),(3,'Washer',22,left)])
    card(fig,.51,.075,.46,.875,fc='#e6f4df')
    fig.text(.74,.89,'Done',fontsize=34,weight='bold',ha='center',color=INK,zorder=6)
    im,_ = shot(finished,(1,-.62,.5),(730,900),1.03); picture(fig,[.555,.33,.37,.54],im)
    for i,(a,b) in enumerate([('Wheels','Spin both by hand. Nothing should rub.'),('Battery','Tug the pack. The straps must hold it.'),
                              ('Service','Hatch and cover come off separately.')]):
        fig.text(.545,.255-.05*i,a,fontsize=14,weight='bold',color=INK,zorder=6); fig.text(.635,.256-.05*i,b,fontsize=12,color=INK,zorder=6)

PAGES = [cover,parts,p3,p4,p5,p6,p7,p8,p9,p10,p11,p12,p13]
def build(number):
    fig = page(number); PAGES[number-1](fig); return fig
def warm(number):
    """Ray trace one page into the cache."""
    plt.close(build(number)); return number

def warm_thumb(k): thumb(k)

if __name__=='__main__':
    wanted = [int(p) for p in sys.argv[4].split(',')] if len(sys.argv)>4 else range(1,len(PAGES)+1)
    # Do all CAD work before the workers split. Its threads do not survive a fork.
    for n in PARTS: mesh(n)
    mesh('MotorTub',FRONT_WALL)
    for y in (-30,30):
        s,c = open_strap(y); MESH[(f'OpenStrap{y}',None)] = [(*facets(s),c)]
    with get_context('fork').Pool(4) as pool:
        pool.map(warm_thumb,TOTAL,chunksize=1)
        pool.map(warm,wanted,chunksize=1)
    PDF.parent.mkdir(parents=True,exist_ok=True)
    with PdfPages(PDF,metadata={'Title':'Self-balancing robot V2 assembly guide','Creator':'scripts/guide.py'}) as out:
        for n in wanted:
            fig = build(n); out.savefig(fig,facecolor=fig.get_facecolor(),dpi=160); plt.close(fig)
    print('Saved',PDF)
