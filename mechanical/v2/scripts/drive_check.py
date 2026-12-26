"""DRV-01. Sweep an Ø8 × 12 socket in the open tub with both motors installed."""
from rebuild import A, Part, V, box, folder

doc = A.openDocument(str(folder/'B2_Service.FCStd'))
# Assemble before adding the frame, wheels or cables. The socket surrounds
# the nut and shank, so omit those items from the solid tool envelope test.
obstacles = [doc.MotorTub, doc.LeftMotor, doc.RightMotor, doc.EndPlate, doc.EndPlate001,
             doc.LeftLiner, doc.RightLiner]
for side, sign in [('Left',1),('Right',-1)]:
    for end in ('Front','Rear'):
        name = side+'Plate'+end
        nut = doc.getObject(name+'Nut').Shape.optimalBoundingBox()
        x,z = nut.Center.x,nut.Center.z
        assert abs(abs(x)-16)<.001 and abs(z-16)<.001
        face = nut.YMax if sign==1 else nut.YMin
        assert abs(face-sign*62.5)<.001
        # Lower the socket 10 mm inboard, then advance it toward the plate.
        inner = face-sign*22
        start = Part.makeCylinder(4,12,V(x,inner,z),V(0,sign,0))
        drop = box(x-4,min(inner,inner+sign*12),z,8,12,45)
        slide = Part.makeCylinder(4,22,V(x,inner,z),V(0,sign,0))
        for move in (start,drop,slide):
            for obj in obstacles:
                if move.BoundBox.intersect(obj.Shape.BoundBox):
                    assert move.common(obj.Shape).Volume < .001,(name,obj.Name)
        print(name,'socket approach clear')
