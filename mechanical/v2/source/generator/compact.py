"""A1-E compact. Datum Z38 stays fixed. Dimensions in mm."""
import FreeCAD as A, Part
from frdm_stack import box as b,V
DROP=11
U1_Y,U1_Z=2.5,-8
FUSE_Y,FUSE_Z=41.5,160
RJ_LIMIT=-57.5
def shell(spine,door,data,shift):
    # Replace the old full-depth jack pocket and the rear part of the
    # washer channel with continuous stock. Leave the side nut entry open.
    stock=b(-22,-68,125,25.25,13,59)
    stock=stock.makeFillet(8,[e for e in stock.Edges if e.BoundBox.ZLength>58 and e.CenterOfMass.x<-21 and e.CenterOfMass.y<-67])
    spine=spine.fuse(stock).fuse(b(3,-65,132,9,10,21)).removeSplitter()
    # Preserve the recessed side panel and recenter it on the shorter rail.
    spine=spine.fuse(b(-11,-68,108,16,2,15)).removeSplitter()
    def shorten(t,z):
        low=t.common(b(-30,-75,0,70,150,z))
        high=t.common(b(-30,-75,z+DROP,70,150,120))
        return low.fuse(shift(high,z=-DROP)).removeSplitter()
    spine=shorten(spine,106)
    door=shorten(door,130)
    spine=spine.cut(b(-11,-69,102,16,3,15))
    # J26 stays at its original elevation. The new Ethernet blind recess
    # is cut with the remaining spine features in retain.py.
    spine=spine.cut(b(-17.35,-71,151.4,14,18,15)).removeSplitter()
    for g in ('Switch','Clamps'):
        data[g]=[(shift(t,z=-DROP) if t.BoundBox.Center.z>110 else t,c) for t,c in data[g]]
    return spine,door

def upright(s):
    t=s.copy()
    t.rotate(V(-12,27,178),V(1,0,0),90)
    t.translate(V(0,FUSE_Y-27,FUSE_Z-178))
    return t

def lead():
    # Short illustrative lead to the inward switch tab.
    pts=[V(-12,FUSE_Y,FUSE_Z-11),V(-12,41.5,144),V(-10,40,139),V(-6,39,135),V(-.5,40,145-DROP),V(-.5,43.0968,145-DROP)]
    return Part.makeCompound([Part.makeCylinder(1.15,(q-p).Length,p,q-p) for p,q in zip(pts,pts[1:])])
