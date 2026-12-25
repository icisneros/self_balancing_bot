"""Illustrate the nominal axial tool approach at the two +Y plate nuts."""
from verify_full import App, Part, V, ROOT
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Polygon, Circle

doc = App.openDocument(str(ROOT/'assembly/V1_Full.FCStd'))
doc.recompute()
body = doc.Chassis.LinkedObject.Document.Base.Shape
motor = doc.LeftDrive.LinkedObject.Document.LeftMotor.Shape
hardware = doc.Fasteners.LinkedObject.Document
ink = '#142e43'
steel = '#92b3c9'
teal = '#408a86'
red = '#c84133'
gold = '#ffcb79'
fig = plt.figure(figsize=(12,6.8),facecolor='#f6f9fb')
plt.rcParams.update({'text.color':ink,'font.size':11})
fig.text(.05,.91,'V1   /   Motor plate nut access',size=20,weight='bold')
fig.text(.95,.917,'SWITCH SIDE    /    Y = +61.3 mm',ha='right',size=11)
fig.text(.05,.842,'The dashed circle represents a socket with an assumed 8 mm outside diameter. Red shows where it enters solid material.')


def section(ax, shape, color):
    for w in shape.slice(V(0,1,0),61.3):
        ax.add_patch(Polygon([(p.x,p.z) for p in w.discretize(Deflection=.01)],
                             fc=color,ec=ink,lw=.7))


for i,(label,x) in enumerate([('Rear',-10.6),('Front',10.6)]):
    ax = fig.add_axes([.055+.47*i,.20,.42,.555])
    ax.axis('off')
    ax.set_aspect('equal')
    ax.set_xlim(x-6.4,x+6.4)
    ax.set_ylim(7,17.4)
    ax.set_title(f'{label} hole   /   X = {x:+.1f} mm',color=ink,weight='bold',size=12,pad=9)
    tool = Part.makeCylinder(4,10,V(x,62.5,12.2),V(0,-1,0))
    for obj,col in ((body,steel),(motor,teal)):
        section(ax,obj,col)
        section(ax,obj.common(tool),red)
    section(ax,hardware.getObject('LeftPlate'+label+'Nut').Shape,gold)
    ax.add_patch(Circle((x,12.2),1.5,fc=ink))
    ax.add_patch(Circle((x,12.2),4,fill=False,ec=ink,lw=1.6,ls='--'))
    ax.text(x,12.2,'M3',ha='center',va='center',weight='bold',color='white')
for i,(label,col) in enumerate([('Printed base',steel),('Motor',teal),('Nut',gold),('Tool conflict',red)]):
    fig.text(.065+.233*i,.117,'●',color=col,fontsize=17)
    fig.text(.087+.233*i,.12,label,weight='bold')
fig.text(.05,.047,'Nominal untrimmed geometry. The motor alone limits a centered socket to about 7.32 mm OD before any working clearance.',fontsize=10)
fig.savefig(ROOT/'measurements/V1_NutAccess.png',dpi=150)
