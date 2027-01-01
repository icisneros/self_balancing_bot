"""Write closed and service poses, and printable trial pieces only."""
from service_bay import *
import os,csv
gui='--color' in sys.argv
if gui:
    import FreeCADGui as G
    G.showMainWindow()


def export_pose(dx):
    document=A.newDocument('Service')
    folder={}
    volumes={}
    for k,s in parts.items():
        g=groups[k]
        if g not in folder:
            folder[g]=document.addObject('App::DocumentObjectGroup',g+'Parts')
        if g.startswith('Lid'):s=shift(s,dx)
        if g=='Flex':s=loop(-1 if k=='DriveLoop' else 1,dx)[0]
        o=document.addObject('Part::Feature',k)
        folder[g].addObject(o)
        o.Shape=s
        o.addProperty('App::PropertyString','Tint','Study').Tint=colors[k]
        volumes[o.Name]=s.Volume
        if gui:
            o.ViewObject.ShapeColor=tuple(v/255 for v in bytes.fromhex(colors[k]))
            o.ViewObject.DisplayMode='Shaded'
            if k=='Face':o.ViewObject.Transparency=80
            if k=='Back':o.ViewObject.Transparency=28
    document.recompute()
    if gui:
        view=G.activeDocument().activeView()
        view.viewAxonometric()
        view.fitAll()
    path=dst/('Open32.FCStd' if dx else 'Closed.FCStd')
    document.saveAs(str(path))
    A.closeDocument(document.Name)
    check=A.openDocument(str(path))
    for k,v in volumes.items():
        s=check.getObject(k).Shape
        assert s.isValid() and abs(s.Volume-v)<.002,k
    A.closeDocument(check.Name)
    print(path,len(volumes),'verified',flush=True)


export_pose(0)
export_pose(32)
# The hook and face must be manufactured as one piece.
trial=A.newDocument('Printed')
for name,s in [('RearShell',parts['Back']),('FrontWithLip',parts['Face'].fuse(parts['Hook']).removeSplitter()),('RadioBridge',parts['RadioKeeper'])]:
    assert len(s.Solids)==1 and s.isValid(),name
    trial.addObject('Part::Feature',name).Shape=s
trial.recompute()
trial.saveAs(str(dst/'TrialParts.FCStd'))
A.closeDocument(trial.Name)
read=A.openDocument(str(dst/'TrialParts.FCStd'))
assert len(read.Objects)==3 and all(o.Shape.isValid() for o in read.Objects)
(dst/'routes.json').write_text(json.dumps(routes,indent=2)+'\n')
with (dst/'lengths.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['Bundle','Group','Polyline mm before bends and terminations','Model diameter mm'])
    for name,r in routes.items():w.writerow([name,groups[name],r['polyline_mm'],2*r['radius']])
    for name in ('DriveLoop','ControlLoop'):w.writerow([name,'Flex',round(loop(1,0)[1],2),6])
if gui:os._exit(0)
