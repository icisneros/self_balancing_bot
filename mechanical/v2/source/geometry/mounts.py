from shield import *
make()
src=A.openDocument(str(Path('radio.FCStd').resolve()))
stay={o.Name:list(zip(o.Shape.childShapes(),o.Palette)) for o in src.Objects if o.Name not in ['Shield','Sockets','SocketMouths','Supports','Spine']}
stay['VMcapacitor']=[(src.Supports.Shape.childShapes()[4],'9d5845')]
frame=src.Spine.Shape.childShapes()[0]
for x,y,d in holes:
 frame=frame.cut(placement(cy(x,y,-9,1.45,5))).cut(placement(cy(x,y,-9,4,1.65)))
assert frame.isValid() and len(frame.Solids)==1
stay['Spine']=[(frame,'20354a')]
installed={g:[(placement(a),c) for a,c in seq] for g,seq in groups.items()}
from groups import save_groups
save_groups('mounts',dict(stay,**installed))
