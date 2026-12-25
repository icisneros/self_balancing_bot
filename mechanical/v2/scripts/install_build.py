"""Promote B2 supports and add reconstructed motor hardware at the V2 axes."""
from saddle import A,V,out,folder
import os,sys
dest=out/'review11'
def build():
    import FreeCADGui as G
    G.showMainWindow()
    src=A.openDocument(str(folder/'trial/B2_Saddle.FCStd'))
    ref=A.openDocument(str(out.parents[1]/'v1/assembly/V1_Fasteners.FCStd'))
    d=A.newDocument('B2Install')
    groups={}
    def add(n,s,c,g,t):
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
        if hasattr(o,'Tint') and not o.Name.startswith('BoltHead'):
            add(o.Name,o.Shape.copy(),o.Tint,o.Module,o.ViewObject.Transparency)
    for o in ref.Objects:
        if not o.Name.startswith(('LeftMotor','RightMotor','LeftPlate','RightPlate')):continue
        s=o.Shape.copy()
        if 'Plate' in o.Name:s.translate(V(5.4 if 'Front' in o.Name else -5.4,0,3.8))
        add(o.Name,s,'e4a95c' if 'Nut' not in o.Name else '8e9aa6','DriveHardware',0)
    d.recompute()
    G.activeDocument().activeView().viewAxonometric()
    G.activeDocument().activeView().fitAll()
    d.saveAs(str(dest/'B2_Install.FCStd'))
    A.closeDocument(d.Name)
if __name__=='__main__':
    build()
    sys.stdout.flush()
    if os.environ.get('QT_QPA_PLATFORM')=='offscreen':os._exit(0)
