"""Orthographic views of the actual board solids in the carrier frame."""
from carrier import App, PACKAGE
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

doc = App.openDocument(str(PACKAGE))
doc.recompute()
fig = plt.figure(figsize=(14,7.4),facecolor='#f7f9fb')
ink='#17324a'
plt.rcParams.update({'text.color':ink,'font.size':10})
fig.text(.04,.915,'V1   /   Electronics package',fontsize=21,weight='bold')
fig.text(.96,.925,'PHASES 4.4–4.6    /    mm',ha='right',weight='bold')
for n,title in enumerate(['01    RedBoard and sensors','02    Motor shield installed','03    Stack depth']):
    ax=fig.add_axes([.04+.392*n,.26,.365 if n<2 else .142,.54])
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title(title,fontsize=12,weight='bold',color=ink,pad=16,loc='left')
    ax.set_xlim((-2,107) if n<2 else (-6,31))
    ax.set_ylim(-80,2)
    if n==2:
        ax.add_patch(Rectangle((28.5,-78),2.5,78,color='#a7b8c8'))
    faces=[]
    for g in doc.Electronics.Group:
        if g.Name=='BoardLayout' or (n==0 and g.Name=='MotorShield'):
            continue
        items = [g] if g.Name=='Backing' else g.Group
        for item in items:
            shape=item.Shape.copy()
            if item!=g:
                shape.Placement=g.Placement.multiply(shape.Placement)
            color='#'+getattr(item,'Finish','dfebe9')
            for s in shape.Solids:
                for face in s.Faces:
                    # Project the planar component faces. Cylindrical side walls
                    # are represented by their bounds in the edge view.
                    if face.Surface.__class__.__name__ != 'Plane':
                        if n==2 and face.Surface.__class__.__name__=='Cylinder' and abs(face.Surface.Axis.x)>.99:
                            b=face.BoundBox
                            faces.append((-b.YMin,color,[(b.XMin,b.ZMin),(b.XMax,b.ZMin),(b.XMax,b.ZMax),(b.XMin,b.ZMax)],[]))
                        continue
                    normal=face.normalAt(0,0)
                    if (normal.x if n<2 else -normal.y)<.999:
                        continue
                    def coords(w):
                        return [(p.y if n<2 else p.x,p.z) for p in w.discretize(Deflection=.05)]
                    faces.append((face.CenterOfMass.x if n<2 else -face.CenterOfMass.y,color,
                                  coords(face.OuterWire),[coords(w) for w in face.Wires if not w.isSame(face.OuterWire)]))
    for _,color,pts,holes in sorted(faces,key=lambda f:f[0]):
        ax.fill(*zip(*pts),fc=color,ec=ink,lw=.45)
        for hole in holes:
            ax.fill(*zip(*hole),fc='#dfebe9',ec=ink,lw=.4)
    if n<2:
        ax.text(38,-37 if not n else -35,'RedBoard' if not n else 'v2.3',ha='center',color='white',weight='bold')
        ax.text(3,-74,'USB side',weight='bold')
        ax.text(101,-74,'Switch side',ha='right',weight='bold')
fig.text(.04,.169,'Mounts',weight='bold',fontsize=12)
fig.text(.04,.125,'M2.5 × 5+5 posts, 5 mm to the PCB underside.')
fig.text(.432,.169,'Sensor orientation',weight='bold',fontsize=12)
fig.text(.432,.125,'IMU holes up, antenna below, both headers down.')
fig.text(.824,.169,'Pin clearance',weight='bold',fontsize=12)
fig.text(.824,.125,'1.9 mm estimated')
fig.text(.04,.055,'Simplified mechanical envelopes   /   Header heights and glue layers are estimates. Wiring and switch are omitted.',color='#50677a')
fig.savefig(PACKAGE.with_suffix('.png'),dpi=155)
