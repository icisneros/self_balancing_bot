"""Render saved wire reservations and section the two switch-side nut pockets."""
from installation import App, V, FULL, HARDWARE, SPACE
from electronics_camera import camera
from carrier import archive
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Polygon

for f in [HARDWARE,HARDWARE.with_name('V1_FastenersAsFound.FCStd'),SPACE]:
    camera(f,V(0,0,65),185,V(1,.35,.22))
d=App.openDocument(str(FULL))
d.recompute()
frame=d.Chassis.LinkedObject.Document
h=d.Fasteners.LinkedObject.Document
w=d.WireSpace.LinkedObject.Document
ink='#162e46'
shell='#c9d7e4'
fig=plt.figure(figsize=(13,8.3),facecolor='#f7f9fc')
plt.rcParams.update({'text.color':ink,'font.size':11})
fig.text(.045,.921,'V1   /   Fastener fit and wiring space',weight='bold',size=21)
fig.text(.955,.93,'PHASE 4.9     /     mm',ha='right',weight='bold')


def axes(rect,title,xlim,ylim):
    a=fig.add_axes(rect)
    a.set_aspect('equal')
    a.set_xlim(*xlim)
    a.set_ylim(*ylim)
    a.axis('off')
    a.set_title(title,loc='left',size=12,color=ink,weight='bold',pad=12)
    return a


def section(a,shape,y,color,alpha=1):
    for wire in shape.slice(V(0,1,0),y):
        a.add_patch(Polygon([(p.x,p.z) for p in wire.discretize(Deflection=.015)],
                            fc=color,ec=ink,lw=.6,alpha=alpha))


a=axes([.04,.18,.45,.655],'Wiring reservations   /   projected from +X',(-70,70),(-17,151))
for obj in (frame.Base,frame.Torso,frame.Cap):
    for wire in obj.Shape.slice(V(1,0,0),0):
        p=wire.discretize(Deflection=.04)
        a.fill([v.y for v in p],[v.z for v in p],fc=shell,ec=ink,lw=.65)
for group in [d.LeftDrive,d.RightDrive]:
    m=group.LinkedObject.Group[0].Shape.BoundBox
    a.add_patch(Rectangle((m.YMin,-12.5),m.YLength,25,fc='#889eae',ec=ink,lw=.6))
pkg=d.Electronics.LinkedObject.Document
for group in (pkg.MotorShield,pkg.Bluetooth,pkg.IMU):
    b=group.Shape.translated(d.Electronics.LinkPlacement.Base).BoundBox
    a.add_patch(Rectangle((b.YMin,b.ZMin),b.YLength,b.ZLength,fc='#e3e8ef',ec='#7894ae',lw=.7))
for i,group in enumerate(w.Clearance.Group):
    for o in group.Group:
        b=o.Shape.BoundBox
        a.add_patch(Rectangle((b.YMin,b.ZMin),b.YLength,b.ZLength,fc='#'+o.Finish,
                              ec=ink,lw=.55,alpha=.76))
    fig.text(.048+i*.091,.125,group.Label,weight='bold',color='#'+o.Finish,size=10)
a.plot([-55,55],[37.5]*2,ls='--',lw=.85,color=ink)
a.text(0,39,'Lower seam',ha='center',color='white',weight='bold',size=9)
a.text(0,16,'Encoder leads',ha='center',size=9)
a.text(-36,0,'Motor',ha='center',color='white')
a.text(36,0,'Motor',ha='center',color='white')
for i,(name,x,title) in enumerate([('LeftPlateRearNut',-10.6,'Rear  /  −X'),('LeftPlateFrontNut',10.6,'Front  /  +X')]):
    ax=axes([.515+i*.225,.495,.205,.298],title,(x-4.7,x+4.7),(7.9,16.5))
    nut=h.getObject(name).Shape
    section(ax,frame.Base.Shape,61.3,shell)
    section(ax,nut,61.3,'#e8b666')
    section(ax,nut.common(frame.Base.Shape),61.3,'#ca3938')
    ax.add_patch(plt.Circle((x,12.2),1.5,color=ink))
    fig.text(.616+i*.225,.451,f'{nut.common(frame.Base.Shape).Volume:.2f} mm³ overlap',ha='center',weight='bold',color='#b43733')
fig.text(.515,.84,'Switch-side end wall   /   Y = +61.3',weight='bold',size=13)
fig.text(.515,.372,'Red regions show where the nuts enter the printed wall.',size=10)
for i,(label,value) in enumerate([('Gearbox   •   4 screws','M3 × 8'),('Plate to base   •   4 screws','M3 × 12'),('Module joints   •   4 screws','M3 × 12')]):
    fig.text(.515,.295-.065*i,label)
    fig.text(.94,.295-.065*i,value,ha='right',weight='bold')
fig.text(.045,.05,'Complete hardware set shown. Wire blocks reserve space only. Nut thickness, head geometry and harness sizes are estimates.',size=10)
fig.savefig(FULL.with_name('V1_Installation.png'),dpi=150)
archive()
