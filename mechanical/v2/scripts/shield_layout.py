"""Adafruit v2.3 packaging geometry and parallel-cover position search (mm)."""
import FreeCAD as A, Part
from frdm_stack import V, box, out
import numpy as np

# Adafruit EAGLE board coordinates (u,v) map to (Y,Z), component side along +X.
HOLES=[(15.24,50.8),(66.04,35.56),(13.97,2.54)]
EDGE=[(0,0),(0,53.34),(64.516,53.34),(66.04,51.816),(66.04,40.386),
      (68.58,37.846),(68.58,5.08),(66.04,2.54),(66.04,0),(0,0)]


def shield():
    pcb=Part.Face(Part.makePolygon([V(0,u,v) for u,v in EDGE])).extrude(V(1.6,0,0))
    for u,v in HOLES:
        pcb=pcb.cut(Part.makeCylinder(1.6,3,V(-.5,u,v),V(1,0,0)))
    return dict(ShieldPCB=pcb,
        Terminals=Part.makeCompound([box(1.6,u-3.6,v-9,9,7.2,18)
                     for u,v in [(3.81,22.86),(65.151,14.224)]]+
                     [box(1.6,16.7,.337,9,7.5,7.2)]),
        Caps=Part.makeCompound([Part.makeCylinder(2.6,6,V(1.6,u,v),V(1,0,0))
                           for u,v in [(48.387,21.717),(13.716,15.367),(7.366,42.037)]]),
        Logic=Part.makeCompound([box(1.6,u-2.6,v-4.45,2,5.2,8.9)
                        for u,v in [(13.97,22.987),(54.356,14.859)]]+[box(1.6,30.33,20.3,1.6,8.94,4.6)]),
        Headers=Part.makeCompound([box(1.6,17.5,43.5,4,47.5,8.5),
                             box(1.6,26.67,1,4,20.32,8.5),box(1.6,49.53,1,4,10.16,8.5)]),
        Servo=box(1.6,5.588,46.355,8.5,7.62,5.08),
        Reset=box(1.6,2.3,32.5,4,6.3,6.5),
        VinPins=box(1.6,20.55,7.6,8.5,2.6,5.1))


def transform(angle,y,z,x):
    rot=A.Rotation(V(1,0,0),angle).multiply(A.Rotation(V(0,0,1),180))
    return A.Placement(V(x,y,z)-rot.multVec(V(0,34.29,26.67)),rot)


def bounds(s):
    b=s.BoundBox
    return np.array([b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax])


def grid(rear,x,backshift=0,front=True):
    target=[]
    for obj in (rear.K64F,rear.AGM01,rear.Adapters,rear.Switch):
        for sol in obj.Shape.Solids:
            f=bounds(sol)
            if obj!=rear.Switch:
                f[[0,3]]-=backshift
            target.append(f)
    for t in (0,90,180,270):
        s=Part.makeCompound(list(shield().values()))
        s.Placement=transform(t,0,0,x)
        if not front:
            s.Placement=A.Placement(V(x,0,0),A.Rotation(V(0,0,1),180),V(0,0,0)).multiply(
                A.Placement(V(-x,0,0),A.Rotation())).multiply(s.Placement)
        b=bounds(s)
        ys,zs=np.mgrid[np.ceil(-51-b[1]):np.floor(51-b[4])+1,
                       np.ceil(40-b[2]):np.floor(140-b[5])+1]
        room=np.full(ys.shape,20.)
        for i in s.Solids:
            b=bounds(i)
            for f in target:
                if f[3]<b[0]-4:continue
                room=np.minimum(room,np.maximum.reduce([ys+b[1]-f[4],zs+b[2]-f[5],
                  f[1]-ys-b[4],f[2]-zs-b[5],np.full(ys.shape,max(b[0]-f[3],f[0]-b[3]))]))
        yield t,ys,zs,room


if __name__=='__main__':
    d=A.openDocument(str(out/'FRDM_Rear.FCStd'))
    for shift in (0,1,1.5):
        for t,y,z,g in grid(d,19.5,shift):
            i=g.argmax()
            print(shift,t,g.size,(g>=1).sum(),round(g.max(),3),y.flat[i],z.flat[i])
