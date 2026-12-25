"""Switch-side camera and presentation of installed dimensions in mm."""
from rocker import App, FULL, V, SWITCH
from electronics_camera import camera
from carrier import archive
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon

camera(SWITCH,V(0,-6,0),32,V(.5,1,.27))
camera(FULL,V(0,0,76),266,V(1,.58,.22))
full = App.openDocument(str(FULL))
full.recompute()
switch = full.PowerSwitch.LinkedObject.Document
origin = full.PowerSwitch.LinkPlacement.Base
frame = full.Chassis.LinkedObject.Document
package = full.Electronics.LinkedObject.Document
p = switch.Dims
ink='#172f43'
teal='#1a8177'
blue='#abc3d6'
bg='#f7f9fb'
plt.rcParams.update({'text.color':ink,'font.size':11})
fig=plt.figure(figsize=(13,6.3),facecolor=bg)
fig.text(.04,.90,'V1   /   Zupayipa rocker switch',size=21,weight='bold')
fig.text(.96,.91,'PHASE 4.7    /    mm',ha='right',weight='bold')
for n,(title,x,y) in enumerate([('Exterior   /   +Y',(-13,13),(-15,15)),
                               ('Mounting section   /   X = 0',(33,66),(78,108)),
                               ('Top section   /   Z = 93',(33,66),(-17,13))]):
    a=fig.add_axes([.03+n*.317,.245,.3,.57])
    a.set_aspect('equal')
    a.set_xlim(*x)
    a.set_ylim(*y)
    a.axis('off')
    a.set_title(title,color=ink,size=12,weight='bold',pad=12)
    if n==0:
        # Front projection of nested profiles and raised I/O symbols.
        for key in ('Bezel','Bevel','Paddle','OnMark','OffMark'):
            obj=switch.getObject(key)
            b=obj.Shape.BoundBox
            if key=='Bevel':
                b=sorted(obj.Shape.Faces,key=lambda f:f.CenterOfMass.y)[-1].BoundBox
            if key=='OffMark':
                a.add_patch(Circle((0,b.Center.z),1.17,fc='none',ec='white',lw=3))
            else:
                a.add_patch(Rectangle((b.XMin,b.ZMin),b.XLength,b.ZLength,
                                      fc='#'+obj.Finish,ec=ink if key!='OnMark' else 'white'))
        a.text(0,-13,'↓   Wheels',ha='center',weight='bold')
        continue
    normal = V(1,0,0) if n==1 else V(0,0,1)
    def draw(shape, color, shift=V()):
        for wire in shape.translated(shift).slice(normal,0 if n==1 else origin.z):
            pts=wire.discretize(Deflection=.015)
            a.add_patch(Polygon([(v.y,v.z if n==1 else v.x) for v in pts],
                                fc=color,ec=ink,lw=.7))
    draw(frame.Torso.Shape,blue)
    for o in switch.RockerSwitch.Group:
        if hasattr(o,'Finish'):
            draw(o.Shape,'#'+o.Finish,origin)
    if n==1:
        a.annotate('Clip',(53,102),(42,106),arrowprops={'arrowstyle':'->'})
        a.annotate('Tabs',(40,87),(37,81),arrowprops={'arrowstyle':'->'})
    else:
        for obj,shade in [(package.Backing,'#c8e9df'),(package.Bluetooth,teal),(package.Adhesive,'#e3b05a')]:
            draw(obj.Shape,shade,full.Electronics.LinkPlacement.Base)
        a.text(42,-11.3,'Bluetooth',color='white',fontsize=9,ha='center')
        a.annotate('Housing',(50,4),(39,10),arrowprops={'arrowstyle':'->'})
for x,line in zip([.18,.50,.815],['20.83 × 14.99 bezel','16.42 inside the wall to tab tips','2.99 minimum to Bluetooth']):
    fig.text(x,.16,line,ha='center',weight='bold')
fig.text(.04,.063,'Nominal installed geometry   /   Clip profile and terminal lengths are estimates. Adhesive around the switch and wiring are omitted.',size=10)
fig.savefig(FULL.with_name('V1_Rocker.png'),dpi=155)
archive()
