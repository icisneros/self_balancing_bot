"""B2 review 08. Fixed crown and replaceable soft packing, all geometry in mm."""
from b2_recess import A,V,Part,box,rounded,out
import sys,os
folder=out/'review8'
def cable_port():
    # Full clear width of the bay, with radiused ends inside the side walls.
    return rounded(5,-53,141,13,106,5,2.5)

def main():
    import FreeCADGui as G
    G.showMainWindow()
    src=A.openDocument(str(out/'review7/B2_Retention.FCStd'))
    d=A.newDocument('BatteryBay')
    groups={}
    def add(n,s,c,g,t=0):
        if g not in groups: groups[g]=d.addObject('App::DocumentObjectGroup',g)
        o=d.addObject('Part::Feature',n)
        o.Shape=s
        o.addProperty('App::PropertyString','Tint').Tint=c
        o.addProperty('App::PropertyString','Module').Module=g
        o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(c))
        o.ViewObject.DisplayMode='Shaded'
        o.ViewObject.Transparency=t
        groups[g].addObject(o)
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Module in ('Crown','Hatch'):continue
        add(o.Name,o.Shape.copy(),o.Tint,o.Module,o.ViewObject.Transparency)
    # Preserve the external shoulders, fastener seats, joint interfaces and fastener access.
    shell=src.CrownFrame.Shape.fuse(src.BatteryFace.Shape).removeSplitter()
    for y in (-32,32):
        shell=shell.cut(box(-5,y-7,190,10,14,11))
        shell=shell.fuse(box(-14,y-7,187,28,14,2))
        shell=shell.fuse(Part.makeCylinder(3.75,16,V(0,y-8,195.75),V(0,1,0)))
    shell=shell.cut(box(-19,-53,145,42,106,41))
    # A higher center recess leaves 3 mm at the sides of both threading wells.
    shell=shell.cut(rounded(-14,-22,185,32,44,11,4))
    # Three threading positions. Keep the original pack lead path at +Y.
    bridge=box(-19,-37,155,4.5,74,22)
    for y in (-26,0,26):
        bridge=bridge.cut(box(-20,y-7,154,3,14,24))
    shell=shell.fuse(bridge).removeSplitter()
    # One common cut before the hatch split keeps the two edges aligned.
    shell=shell.cut(cable_port()).removeSplitter()
    face=box(12,-80,144,30,160,43)
    cap=shell.cut(face).removeSplitter()
    door=shell.common(face).removeSplitter()
    add('CrownFrame',cap,'83cbb9','Crown',62)
    add('BatteryFace',door,'233548','Hatch',68)
    # The modeled soft parts are replaceable liner envelopes, attached only to the robot.
    for sign in (-1,1):
        add('BackLiner',box(-14.5,sign*20-16,155,2,32,22),'667988','Packing')
        add('FloorLiner',box(-11,sign*12-4,145,12,8,4.5),'667988','Packing')
        add('EndLiner',box(-18,38.5 if sign>0 else -53,150,14,14.5,31),'9aafbb','Packing')
    # The free end bears against a removable foam finger on the inside of the hatch.
    add('DoorPad',box(7.5,25,165,15.5,11,5),'ebaa46','Hatch')
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(folder/'B2_Bay.FCStd'))
    A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
