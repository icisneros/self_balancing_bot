"""Build the upper V1 modules from native FreeCAD features. Lengths in mm."""
import FreeCAD as App
import Part, Sketcher
from pathlib import Path
from math import sqrt, atan2, sin, cos, pi
V = App.Vector
ROOT = Path(__file__).resolve().parents[1]
COMMON = dict(ShellWidth=112.5, ShellDepth=38, Wall=2.5, TabThickness=2.5,
              HoleDiameter=3.7, HoleOffset=4.5)
DIMS = {
    'Torso': dict(COMMON, SeamHeight=89, LowerLip=4, UpperLip=3, LipInset=1.5,
                  UsbHeight=12, UsbWidth=11, UsbBottom=45, UsbFront=10.2,
                  SwitchHeight=19, SwitchWidth=12.5, SwitchBottom=27, SwitchFront=12.75,
                  GuideReach=3, GuideThickness=1, GuideFront=7, StopHeight=1.6),
    'Top': dict(COMMON, CapHeight=60, SocketDepth=3.5, SocketInset=0.9,
                RoofDrop=13.5, LoopOffset=0)
}
STLS = {'Torso':'torso_v1_extended_19mm.stl','Top':'top_v3 v3.stl'}

def target(name):
    return ROOT/'parts'/(name+'.FCStd')

class Model:
    def __init__(self,name):
        self.doc=App.newDocument(name)
        params=self.new('App::VarSet','Params')
        for key,value in DIMS[name].items():
            params.addProperty('App::PropertyLength',key,'Dimensions')
            setattr(params,key,value)

    def new(self,kind,name):
        return self.doc.addObject(kind,name)

    def set(self,obj,key,value):
        if isinstance(value,str):
            obj.setExpression(key,value)
        elif key.startswith('Placement'):
            pos=obj.Placement
            point=pos.Base
            setattr(point,key[-1],value)
            pos.Base=point
            obj.Placement=pos
        else:
            setattr(obj,key,value)

    def locate(self,obj,xyz):
        for axis,value in zip('xyz',xyz):
            self.set(obj,'Placement.Base.'+axis,value)

    def box(self,name,origin,sizes,radius=None):
        obj=self.new('Part::Box',name)
        self.locate(obj,origin)
        for key,value in zip(('Length','Width','Height'),sizes):
            self.set(obj,key,value)
        if radius is None:
            return obj
        fillet=self.new('Part::Fillet',name+'Corners')
        fillet.Base=obj
        fillet.Edges=[(i,radius,radius) for i in (2,4,6,8)]
        return fillet

    def join(self,name,items):
        obj=self.new('Part::MultiFuse',name)
        obj.Shapes=items
        obj.Refine=True
        return obj

    def cut(self,name,base,tools):
        if len(tools)>1:
            tool=self.new('Part::Compound',name+'Tools')
            tool.Links=tools
        else:
            tool=tools[0]
        obj=self.new('Part::Cut',name)
        obj.Base=base
        obj.Tool=tool
        obj.Refine=True
        return obj

    def profile(self,name,path,origin,rotation,length):
        # Each entry contains an endpoint or a point on an arc and its endpoint.
        sk=self.new('Sketcher::SketchObject',name+'Profile')
        sk.Placement=App.Placement(V(),rotation)
        self.locate(sk,origin)
        a=V(*path[0])
        for entry in path[1:]+path[:1]:
            b=V(*entry[-2:])
            curve=Part.LineSegment(a,b) if len(entry)==2 else Part.Arc(a,V(*entry[:2]),b)
            i=sk.addGeometry(curve)
            sk.addConstraint(Sketcher.Constraint('Block',i))
            a=b
        obj=self.new('Part::Extrusion',name)
        obj.Base=sk
        obj.DirMode='Normal'
        obj.Solid=True
        self.set(obj,'LengthFwd',length)
        return obj

    def tabs(self,level,root):
        # R5 outer lobe tangent to a concave root arc. Extrude toward -Y.
        z=sqrt((5+root)**2-(3.5-root)**2)
        angle=atan2(z,3.5-root)
        tx=root+root*cos(angle)
        tz=-z+root*sin(angle)
        mx=root+root*cos((pi+angle)/2)
        mz=-z+root*sin((pi+angle)/2)
        tabs,holes=[],[]
        for sign,x,hx in [(-1,0,'-Params.HoleOffset'),(1,'Params.ShellWidth','Params.ShellWidth + Params.HoleOffset')]:
            path=[(0,-z),(sign*mx,mz,sign*tx,tz),(sign*8.5,0,sign*tx,-tz),
                  (sign*mx,-mz,0,z)]
            tabs.append(self.profile('Ear',path,(x,level,'Params.ShellDepth / 2'),
                                     App.Rotation(V(1,0,0),90),'Params.TabThickness'))
            hole=self.new('Part::Cylinder','Fastener')
            hole.Placement=App.Placement(V(),App.Rotation(V(1,0,0),90))
            self.locate(hole,(hx,'('+level+') + 1 mm','Params.ShellDepth / 2'))
            hole.setExpression('Height','Params.TabThickness + 2 mm')
            hole.setExpression('Radius','Params.HoleDiameter / 2')
            holes.append(hole)
        return tabs,holes

    def rounded(self,name,inset,start,height,radius):
        return self.box(name,(inset,start,inset),
                        ('Params.ShellWidth - 2 * '+inset,height,'Params.ShellDepth - 2 * '+inset),radius)

    def torso(self):
        end='Params.SeamHeight - 19 mm'
        main=self.box('OuterWall',(0,-19,0),('Params.ShellWidth','Params.SeamHeight','Params.ShellDepth'),2.5)
        lip=self.rounded('Spigots','Params.LipInset','-19 mm - Params.LowerLip',
                         'Params.SeamHeight + Params.LowerLip + Params.UpperLip',3.5)
        cavity=self.rounded('Interior','Params.Wall','-20 mm - Params.LowerLip',
                            'Params.SeamHeight + Params.LowerLip + Params.UpperLip + 2 mm',2.5)
        lower,h1=self.tabs('Params.TabThickness - 19 mm',3)
        upper,h2=self.tabs(end,2.5)
        shell=self.join('ShellWithLips',[main,lip]+lower+upper)
        hollow=self.cut('HollowShell',shell,[cavity])
        guides=[]
        for x in ['Params.Wall','Params.ShellWidth - Params.Wall - Params.GuideReach']:
            guides.append(self.box('Guide',(x,'-2 mm - Params.StopHeight','Params.GuideFront'),
                                   ('Params.GuideReach','Params.SeamHeight - 17 mm + Params.StopHeight','Params.GuideThickness')))
            guides.append(self.box('Stop',(x,'-2 mm - Params.StopHeight','Params.GuideFront - 2 mm'),
                                   ('Params.GuideReach','Params.StopHeight',2)))
        shell=self.join('GuidedShell',[hollow]+guides)
        openings=[]
        for key,x in [('Usb',-1),('Switch','Params.ShellWidth - Params.Wall - 1 mm')]:
            p='Params.'+key
            openings.append(self.box(key+'Opening',(x,p+'Bottom',p+'Front'),
                                     ('Params.Wall + 2 mm',p+'Height',p+'Width')))
        return self.cut('TorsoFinished',shell,h1+h2+openings)

    def slopes(self,base,inside):
        # Sloped roof rises 0.72 mm per mm of run. Offset normal to the slope.
        y='Params.CapHeight - Params.RoofDrop'
        if inside:
            y+=' - Params.Wall * '+str(sqrt(1+0.72**2))
        tools=[]
        for sign,x in [(1,0),(-1,'Params.ShellWidth')]:
            tools.append(self.profile('Bevel',[(-5*sign,-3.6),(40*sign,28.8),(40*sign,40),(-5*sign,40)],
                                      (x,y,-1),App.Rotation(),'Params.ShellDepth + 2 mm'))
        return self.cut('InnerRoof' if inside else 'OuterRoof',base,tools)

    def loops(self):
        items=[]
        y='Params.CapHeight - Params.RoofDrop - 46.5 mm + Params.LoopOffset'
        for sign,x,start in [(-1,0,-2.2),(1,'Params.ShellWidth','Params.ShellWidth')]:
            arch=[(46.141366,-4),(49.05,-4),(52.256481,0,49.05,4),(46.141366,4),
                  (46.141366,2),(47.75,2),(50.199544,0,47.75,-2),(46.141366,-2)]
            items.append(self.profile('SuspensionArch',arch,(start,y,'Params.ShellDepth / 2'),
                                      App.Rotation(V(1,1,1),120),2.2))
            for dz in [' - 4 mm',' + 2 mm']:
                path=[(0,43.25),(sign*1.3316,44.0304,sign*2.2,46.141366),(0,46.141366)]
                items.append(self.profile('Anchor',path,(x,y,'Params.ShellDepth / 2'+dz),App.Rotation(),2))
        return items

    def top(self):
        outside=self.box('Cover',(0,0,0),('Params.ShellWidth','Params.CapHeight','Params.ShellDepth'),2.5)
        inside=self.rounded('Interior','Params.Wall',-1,'Params.CapHeight - Params.Wall + 1 mm',2.5)
        socket=self.rounded('Socket','Params.SocketInset',-1,'Params.SocketDepth + 1 mm',4.1)
        tabs,holes=self.tabs('Params.TabThickness',2.5)
        cap=self.cut('HollowCover',self.slopes(outside,False),[self.slopes(inside,True)])
        cap=self.cut('Recess',cap,[socket])
        cap=self.join('SuspendedCover',[cap]+tabs+self.loops())
        return self.cut('TopFinished',cap,holes)

def build(name):
    model=Model(name)
    result=model.torso() if name=='Torso' else model.top()
    doc=model.doc
    doc.recompute()
    for obj in doc.Objects:
        if not obj.isValid():
            raise RuntimeError((obj.Name,obj.State,obj.getStatusString()))
        obj.Visibility=obj in (result,doc.Params)
    s=result.Shape
    print(name,s.Volume,s.isValid(),len(s.Solids),s.optimalBoundingBox())
    assert s.isValid() and len(s.Solids)==1
    doc.saveAs(str(target(name)))
    App.closeDocument(doc.Name)

if __name__=='__main__':
    for name in DIMS:
        build(name)
