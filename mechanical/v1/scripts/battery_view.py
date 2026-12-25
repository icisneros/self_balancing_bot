"""Installed power system from the linked FreeCAD documents."""
from battery import App, FULL, V
from power_install import KIT
from carrier import archive
from electronics_camera import camera
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon

camera(KIT,V(8,15,0),80,V(1,.18,.22))
doc = App.openDocument(str(FULL))
doc.recompute()
frame = doc.Chassis.LinkedObject.Document
h = doc.BatteryHarness
kit = h.LinkedObject.Document
ink,blue,pad,shell = '#193650','#1e5792','#42a896','#adc2d4'
fig=plt.figure(figsize=(14,8.4),facecolor='#f8fafc')
plt.rcParams.update({'text.color':ink,'font.size':11})
fig.text(.04,.924,'V1   /   Battery installation',size=22,weight='bold')
fig.text(.96,.93,'TURNIGY   3S   /   0.087 kg     •     mm',ha='right',weight='bold')


def panel(rect,title,limits):
    a=fig.add_axes(rect)
    a.set_aspect('equal')
    a.set_xlim(*limits[0])
    a.set_ylim(*limits[1])
    a.axis('off')
    a.set_title(title,color=ink,loc='left',size=12,weight='bold',pad=10)
    return a


def section(ax,normal,distance,coords):
    for obj,col in [(frame.Cap,shell),(frame.Torso,'#667f96'),(doc.Battery,blue),
                    (doc.UsbSidePad,pad),(doc.SwitchSidePad,pad)]:
        for w in obj.Shape.slice(normal,distance):
            pts=[coords(v) for v in w.discretize(Deflection=.03)]
            ax.add_patch(Polygon(pts,fc=col,ec=ink,lw=.9))


a=panel([.035,.438,.565,.395],'01   /   Cap section through pack center',((-59,59),(118,189)))
section(a,V(1,0,0),0,lambda v:(v.y,v.z))
a.text(0,151,'77 × 33',color='white',size=14,weight='bold',ha='center')
a.text(0,142,'Center Z = 148',color='white',ha='center')
a.plot([-53,50],[126.5,126.5],ls='--',lw=.9,color=ink)
a.annotate('',(0,131.5),(0,126.5),arrowprops={'arrowstyle':'<->','shrinkA':0,'shrinkB':0})
a.text(3,127,'5 recess',fontsize=10)
a.text(-36,120,'Cap rim  Z = 126.5',fontsize=10)
b=panel([.612,.438,.35,.395],'02   /   Across one Velcro pad',((-30,47),(118,189)))
section(b,V(0,1,0),17.5,lambda v:(v.x,v.z))
b.text(-2.5,148,'20',color='white',weight='bold',ha='center')
b.text(12,148,'9',ha='center')
b.annotate('4',(-14.5,149),(-26,158),arrowprops={'arrowstyle':'->'})
b.text(22,152,'4   compressed pad',color='#157866',weight='bold',fontsize=10)
b.text(22,144,'9   opposite gap',fontsize=10)
b.text(22,136,'2   above foam',fontsize=10)
b.add_patch(Rectangle((-16,118),4,11.5,fc='#d9e7df',ec=ink,lw=.8))
c=panel([.03,.096,.565,.26],'03   /   Looking into the open cap',((-59,59),(-22,22)))
section(c,V(0,0,1),148,lambda v:(v.y,v.x))
c.text(0,-4,'Velcro on rail side',ha='center',color='white')
# Projected routing, showing connectors at two different heights.
for o in kit.Harness.Group:
    bound=o.Shape.translated(h.LinkPlacement.Base).BoundBox
    if o.Name.startswith(('XT60','JST','RobotPigtail')):
        c.add_patch(Rectangle((bound.YMin,bound.XMin),bound.YLength,bound.XLength,
                              fc='#'+o.Finish,ec=ink,lw=.8))
for x,start,r,end,col in [(0,40,6,23,'#c53340'),(3,40,4.5,-4,'#ad8424')]:
    from math import pi, sin, cos
    angles=[i*pi/50 for i in range(51)]
    c.plot([38.5]+[start+r*sin(t) for t in angles]+[end],
           [x]+[x+r*(1-cos(t)) for t in angles]+[x+2*r],lw=1.6,color=col)
fig.text(.635,.318,'Connector space',weight='bold',size=13)
fig.text(.635,.263,'XT60 pair and JST-XH plug share the 9 mm gap.')
fig.text(.635,.215,'Their positions overlap in this view at different heights.')
fig.text(.635,.157,'0.4 mm estimated XT60 wall clearance',color='#a34a21',weight='bold')
fig.text(.04,.042,'Proposed lead routing only. Connector dimensions, wire bends and pad footprints are estimates. Robot-side leads stop at short pigtails.',size=10)
fig.savefig(FULL.with_name('V1_Battery.png'),dpi=155)
archive()
