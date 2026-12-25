"""Review 05 B2. Standalone FreeCAD Python. All coordinates in mm."""
from panel import A,V,Part,box,disc
import os,sys
from pathlib import Path
out=Path(__file__).resolve().parents[1]/'concepts'
Y=61.5
# contact plane, new Z, old Z
axes={'LowerJoint':[(-10,49,48)],'UpperJoint':[(-10,154,154)],
      'Clamps':[(12,65,60),(12,135,136)],'HatchClamps':[(12,171,168)]}
def rounded(x,y,z,l,w,h,r):
    b=box(x,y,z,l,w,h)
    return b.makeFillet(r,[e for e in b.Edges if e.BoundBox.ZLength>h-.01])
def pocket(s,x,y,z):
    # Front driver well, through-hole, rear socket and open lateral nut channel.
    rear=disc(-30,y,z,5.5,x+26).fuse(box(-30,y if y>0 else y-18,z-5.5,x+26,18,11))
    return s.cut(rear).cut(disc(x+4,y,z,4.8,35-x)).cut(disc(x-4.1,y,z,1.8,8.2))
def main():
    import FreeCADGui as G
    G.showMainWindow()
    from pathlib import Path
    src=A.openDocument(str(out/'review4/B2_Assembly.FCStd'))
    d=A.newDocument('RecessedB2')
    groups={}
    def add(n,s,c,g,t=0):
        if g not in groups:groups[g]=d.addObject('App::DocumentObjectGroup',g)
        o=d.addObject('Part::Feature',n)
        o.Shape=s
        o.addProperty('App::PropertyString','Tint').Tint=c
        o.addProperty('App::PropertyString','Module').Module=g
        o.ViewObject.ShapeColor=tuple(i/255 for i in bytes.fromhex(c))
        o.ViewObject.DisplayMode='Shaded'
        o.ViewObject.Transparency=t
        groups[g].addObject(o)
    for o in src.Objects:
        if not hasattr(o,'Tint') or o.Name in ['Eye','Eye001','MotorTub','Frame','CrownFrame','SeatedCover','BatteryFace']:continue
        s=o.Shape.copy()
        if o.Module in axes:
            p=s.BoundBox.Center
            _,z,old=min(axes[o.Module],key=lambda a:abs(a[2]-p.z))
            s.translate(V(-6 if o.Module=='HatchClamps' else 0,(Y-abs(p.y))*(1 if p.y>0 else -1),z-old))
        add(o.Name,s,o.Tint,o.Module,o.ViewObject.Transparency)
    # Preserve tub including motor registers, remove external ears above the seats.
    base=src.MotorTub.Shape.common(box(-30,-65,-20,60,130,62))
    mid=rounded(-24,-68,42,50,136,104,8).cut(box(-21,-55,41,44,110,106))
    mid=mid.cut(box(-11,-75,112,16,22,16))
    mid=mid.cut(box(-9,62,102.5,18,10,23))
    mid=mid.cut(box(-6.5,53,104.3,13,12,19.4)).cut(box(-8,54,103,16,5.5,22))
    cap=box(-24,-68,146,50,136,58)
    cap=cap.makeFillet(22,[e for e in cap.Edges if e.BoundBox.XLength>49 and e.BoundBox.ZMin>203])
    cap=cap.makeFillet(8,[e for e in cap.Edges if e.BoundBox.XLength<.01 and e.BoundBox.ZMax>147])
    cap=cap.cut(box(-21,-50,149,42,100,39)).cut(box(5,-18,145,13,36,5))
    for sign in [-1,1]:
        y=sign*32
        cap=cap.cut(rounded(-14,y-7,191.5,28,14,15,4))
        bar=Part.makeCylinder(4.5,16,V(0,y-8,199),V(0,1,0))
        cap=cap.fuse(bar)
    def join(lo,hi,seam,z):
        for sign in [-1,1]:
            y=sign*Y
            # The lower tongue fits a channel open to the seam below.
            a=56 if sign==1 else -68
            hi=hi.cut(box(-10,55.7 if sign==1 else -69,seam-.1,4.3,13.3,z-seam+6.4))
            tongue=box(-10,a,seam-5,4,12,z-seam+11)
            lo=lo.fuse(tongue).cut(disc(-11,y,z,1.8,6))
            hi=pocket(hi,-10,y,z)
            # Short locating keys set back from tool paths
            length=7 if sign==1 else 5
            lo=lo.fuse(box(-3,sign*58.5-1.5,seam-.5,length,3,3.5))
            hi=hi.cut(box(-3.3,sign*58.5-1.8,seam-.1,length+.6,3.6,3.5))
        return lo.removeSplitter(),hi.removeSplitter()
    base,mid=join(base,mid,42,49)
    mid,cap=join(mid,cap,146,154)
    for sign in [-1,1]:
        for z in (65,135):mid=pocket(mid,12,sign*Y,z)
        cap=pocket(cap,12,sign*Y,171)
    face=box(12,-80,41,30,160,106)
    panel=mid.common(face)
    frame=mid.cut(face)
    for sign in [-1,1]:
        panel=panel.fuse(box(19,sign*36-1.5,52,4.2,3,84))
        panel=panel.fuse(box(9,sign*58.5-1.7,78,3.3,3.4,24))
        frame=frame.cut(box(8.6,sign*58.5-2,77.7,4,4,24.6))
    opening=box(12,-80,148,30,160,41)
    hatch=cap.common(opening)
    cap=cap.cut(opening)
    add('MotorTub',base,'233548','Plinth',64)
    add('Frame',frame.removeSplitter(),'1e3047','Structure',55)
    add('SeatedCover',panel.removeSplitter(),'83cbb9','Skin',64)
    add('CrownFrame',cap.removeSplitter(),'83cbb9','Crown',62)
    add('BatteryFace',hatch.removeSplitter(),'233548','Hatch',68)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(out/'review5/B2_Recessed.FCStd'))
    A.closeDocument(d.Name)
    A.closeDocument(src.Name)
if __name__=='__main__':
    main()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':
        sys.stdout.flush()
        os._exit(0)
