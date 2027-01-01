"""Drive service: plate nut access, motor and retainer paths, recessed screws, wheel hardware."""
from rebuild import A, Part, V, box, folder, station, screw_x

doc = A.openDocument(str(folder/'B2_Service.FCStd'))
def shape(name): return doc.getObject(name).Shape
def moved(s,x=0,y=0,z=0):
    s = s.copy()
    s.translate(V(x,y,z))
    return s
def overlap(a,b):
    return a.common(b).Volume if a.BoundBox.intersect(b.BoundBox) else 0

# DRV-01. Sweep an Ø8 × 12 socket in the open tub with both motors and the retainer fitted.
# Assemble before adding the frame, wheels or cables. The socket surrounds
# the nut and shank, so omit those items from the solid tool envelope test.
obstacles = [doc.MotorTub, doc.LeftMotor, doc.RightMotor, doc.EndPlate, doc.EndPlate001,
             doc.MotorRetainer]
OFFSET = 12
for side, sign in [('Left',1),('Right',-1)]:
    for end in ('Front','Rear'):
        name = side+'Plate'+end
        nut = doc.getObject(name+'Nut').Shape.optimalBoundingBox()
        x,z = nut.Center.x,nut.Center.z
        assert abs(abs(x)-16)<.001 and abs(z-16)<.001
        face = nut.YMax if sign==1 else nut.YMin
        assert abs(face-sign*62.5)<.001
        # Lower the socket inboard of the gusset, then advance it toward the plate.
        inner = face-sign*(OFFSET+12)
        start = Part.makeCylinder(4,12,V(x,inner,z),V(0,sign,0))
        drop = box(x-4,min(inner,inner+sign*12),z,8,12,45)
        slide = Part.makeCylinder(4,OFFSET+12,V(x,inner,z),V(0,sign,0))
        for move in (start,drop,slide):
            for obj in obstacles:
                assert overlap(move,obj.Shape) < .001,(name,obj.Name)
        print(name,'socket approach clear')

tub,cap = shape('MotorTub'),shape('MotorRetainer')
# Motors slide in from the ends with the retainer and plates off.
for name,sign in (('LeftMotor',1),('RightMotor',-1)):
    for t in [.25,.5,1,2]+list(range(3,82)):
        assert overlap(moved(shape(name),y=sign*t),tub)<.001,(name,t)
    # Seated motors have 0.3 play all round before the saddle or retainer stops them.
    for axis in 'xz':
        for direction in (-1,1):
            for t,stop in ((.25,False),(.4,True)):
                s = moved(shape(name),**{axis:direction*t})
                assert (overlap(s,tub)+overlap(s,cap)>.001)==stop,(name,axis,direction*t)
print('motor insertion and retention clear')
# The retainer drops straight in and stays below the middle frame.
for t in [.1,.25,.5,1,2]+list(range(3,61)):
    for name in ('MotorTub','LeftMotor','RightMotor'):
        assert overlap(moved(cap,z=t),shape(name))<.001,(t,name)
assert cap.BoundBox.ZMax<shape('Frame').BoundBox.ZMin-20
bolts = [o for o in doc.Objects if o.Name.startswith('RetainerBolt')]
nuts = [o for o in doc.Objects if o.Name.startswith('RetainerNut')]
assert len(bolts)==len(nuts)==4
for bolt,nut in zip(bolts,nuts):
    b = bolt.Shape.BoundBox
    assert b.ZMax<6 and b.ZMin>tub.BoundBox.ZMin,bolt.Name    # Head below the 6 high foot
    x,y = b.Center.x,b.Center.y
    assert abs(abs(x)-screw_x)<.001 and abs(abs(y)-station)<.001
    driver = Part.makeCylinder(3,60,V(x,y,b.ZMax+.01))
    for name in ('MotorTub','MotorRetainer','LeftMotor','RightMotor'):
        assert overlap(driver,shape(name))<.001,(bolt.Name,name)
    for t in (0,.5,1,2,3,4,6,8):
        assert overlap(moved(nut.Shape,y=-t if y>0 else t),tub)<.001,(nut.Name,t)
    turned = nut.Shape.copy()
    turned.rotate(V(x,y,0),V(0,0,1),30)
    assert overlap(turned,tub)>.001,nut.Name
print('retainer path, recessed heads and captive nuts clear')
# A full wheel turn is axisymmetric about Y, so test each screw head as a swept ring.
for side,sign in (('Left',1),('Right',-1)):
    screws = [o for o in doc.Objects if o.Name.startswith(side+'WheelScrew')]
    assert len(screws)==2
    for o in screws:
        assert overlap(o.Shape,shape(side+'Wheel'))<.001 and overlap(o.Shape,shape(side+'Hub'))<.001
        back = o.Shape.BoundBox.YMin if sign>0 else -o.Shape.BoundBox.YMax
        assert back>72.5,'Wheel screw passes the hub back face'
    assert overlap(shape(side+'SetScrew'),shape(side+'Motor'))<.001
print('wheel hardware clear')
