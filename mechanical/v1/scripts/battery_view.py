"""Draw central sections from the installed FreeCAD geometry."""
from battery import App, FULL, V
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

doc=App.openDocument(str(FULL))
doc.recompute()
frame=doc.Chassis.LinkedObject.Document
ink='#182f47'
fig=plt.figure(figsize=(13.8,6.3),facecolor='white')
fig.text(.045,.91,'V1   /   Battery placement',size=21,weight='bold',color=ink)
fig.text(.955,.91,'TURNIGY    •    3S  1000 mAh    /    0.087 kg',ha='right',color=ink,size=12)
for i,(normal,width) in enumerate([(V(1,0,0),64),(V(0,1,0),25)]):
    ax=fig.add_axes(([.04,.155,.62,.66],[.68,.155,.28,.66])[i])
    ax.set_aspect('equal')
    ax.set_xlim(-width,width)
    ax.set_ylim(119,194)
    ax.axis('off')
    for item,color in [(frame.Cap,'#748fa8'),(frame.Torso,'#4aa49e'),(doc.Battery,'#1c61b7')]:
        for wire in item.Shape.slice(normal,0):
            points=wire.discretize(Deflection=.01)
            ax.fill([p[1-i] for p in points],[p.z for p in points],fc=color,ec=ink,lw=1.0)
    ax.text(0,192,['FRONT SECTION   /   X = 0','SIDE SECTION   /   Y = 0'][i],ha='center',color=ink,weight='bold',size=11)
    ax.plot(0,164.967,'+',color='white',ms=11,mew=1.6)
    ax.text(0,155,['77 × 33','20 × 33'][i],ha='center',color='white',weight='bold',size=11)
    ax.text(0,132,['Center 164.97 above axle','6.5 each side'][i],ha='center',size=10,color=ink)
fig.text(.045,.072,'Nominal body fit in mm    /    1.0 minimum roof gap    /    Leads, connectors and retention omitted',color=ink,size=12)
fig.savefig(FULL.with_name('V1_Battery.png'),dpi=155)
