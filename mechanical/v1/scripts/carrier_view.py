"""Installed sections through the saved assembly, with photo reference points."""
from carrier import App, FULL
from battery import V
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

package = App.openDocument(str(FULL.with_name("V1_Electronics.FCStd")))
doc = App.openDocument(str(FULL))
doc.recompute()
frame = doc.Chassis.LinkedObject.Document
board = package.Backing.Shape.copy()
board.Placement = doc.Electronics.LinkPlacement.multiply(board.Placement)
layout = doc.Electronics.LinkedObject.Document.BoardLayout
ink, shell, foam, accent = '#172f43', '#9eb5c6', '#9cdece', '#a5431f'
plt.rcParams.update({'text.color': ink, 'font.size': 10})
fig = plt.figure(figsize=(12, 6.7))
fig.text(.05,.91,'V1   /   Removable electronics carrier', weight='bold',size=20)
fig.text(.95,.91,'PHASE 4.3    /    mm', ha='right', weight='bold')
bounds = board.BoundBox


def section(rect, title, normal, offset, limits):
    ax = fig.add_axes(rect)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_xlim(*limits[0])
    ax.set_ylim(*limits[1])
    ax.set_title(title, color=ink, fontsize=11, weight='bold', pad=12)
    for shape, color in [(frame.Torso.Shape, shell), (board, foam)]:
        for wire in shape.slice(normal, offset):
            pts = wire.discretize(Deflection=.01)
            ax.fill([p.y if normal.x else p.x for p in pts], [p.z for p in pts],
                    fc=color, ec=ink, lw=1)
    return ax


a = section([.04,.16,.56,.64], 'Component face   /   X = −14', V(1,0,0), -14,
            ((-63,63),(32,133)))
a.text(0,125,'TOP   •   105 × 78',ha='center',weight='bold')
for name in ('Shield','IMU','Bluetooth'):
    y = bounds.YMin + getattr(layout,name+'Across').Value
    z = bounds.ZMax - getattr(layout,name+'Down').Value
    a.plot(y,z,'+',color=accent,ms=12,mew=2)
    a.text(y,z-4,name,ha='center',va='top',weight='bold')
a.text(-51,45,'USB',weight='bold')
a.text(51,45,'Switch',ha='right',weight='bold')
b = section([.62,.49,.33,.31], 'Lower corner   /   Y = +51.5', V(0,1,0), 51.5,
            ((-20,-4),(50,60)))
b.annotate('Compressed edge',(-13.5,57),(-10,58),arrowprops={'arrowstyle':'->'})
b.annotate('0.25 gap',(-13,54.625),(-10,55),arrowprops={'arrowstyle':'->'})
b.annotate('Stop',(-13,53.5),(-10,52),arrowprops={'arrowstyle':'->'})
c = section([.62,.15,.33,.24], 'Center   /   Y = 0', V(0,1,0), 0,
            ((-20,-4),(49,57)))
c.annotate('4 thick',(-14,54),(-11,55),arrowprops={'arrowstyle':'->'})
c.annotate('Bottom Z = 51.5',(-14,51.5),(-11,50),arrowprops={'arrowstyle':'->'})
fig.text(.05,.066,'Green shows the installed foam envelope. Blue shows the torso. Crosses mark estimated board centers only.',size=11)
fig.savefig(FULL.with_name('V1_Carrier.png'),dpi=145)
