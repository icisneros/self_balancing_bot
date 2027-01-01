"""A1-E drive housing. Dimensions in mm from the wheel axle."""
import Part
from frdm_stack import box, V

Y = V(0,1,0)
HALF = 24
FLOOR = -16
RADIUS = 10
PLATE_INSET = 1.5
SHOULDER = 22.5
LAND = 35
SEAM = 38
# Electronics construction coordinates have their shell center at X = 2.
# All published geometry is expressed about the wheel axle.
AXLE_X = 2
JOINT_SHIFT = AXLE_X + 7.25

def section(x, y, z, depth, width, radius):
    """Rounded plan wire at one height, centered on x."""
    block = box(x-depth/2,y-width/2,z,depth,width,1)
    block = block.makeFillet(radius,[e for e in block.Edges if e.BoundBox.ZLength>.99])
    return min(block.Faces,key=lambda f:f.CenterOfMass.z).OuterWire

def rounded_floor(solid, z, radius):
    edges = [e for e in solid.Edges if e.BoundBox.YLength>1 and e.BoundBox.ZMax<z+.001]
    assert len(edges)==2
    return solid.makeFillet(radius,edges)

def plate(sign):
    """Matching offset from both straight walls and both floor arcs."""
    inset = PLATE_INSET
    y = 65 if sign>0 else -67.5
    plate = box(-HALF+inset,y,FLOOR+inset,2*(HALF-inset),2.5,22-FLOOR-inset)
    plate = rounded_floor(plate,FLOOR+inset,RADIUS-inset)
    top = [e for e in plate.Edges if e.BoundBox.YLength>2 and e.BoundBox.ZMin>21.99]
    plate = plate.makeFillet(6,top)
    for x,z,r in [(0,0,5),(0,-8.5,1.8),(0,8.5,1.8),(-16,16,1.8),(16,16,1.8)]:
        plate = plate.cut(Part.makeCylinder(r,4,V(x,y-.5,z),Y))
    return plate

def housing(seed):
    # The plan widens in Y only. Both X faces stay vertical.
    lower = box(-HALF,-65,FLOOR,2*HALF,130,SHOULDER-FLOOR)
    lower = rounded_floor(lower,FLOOR,RADIUS)
    # Break the perimeter where the two removable end plates seat.
    rims = [e for e in lower.Edges if e.BoundBox.ZLength>20]
    lower = lower.makeFillet(PLATE_INSET,rims)
    root = section(0,0,SHOULDER,48,130,PLATE_INSET)
    rim = section(0,0,LAND,48,136,8)
    collar = Part.makeLoft([root,rim],True,True)
    outer = lower.fuse(collar).fuse(Part.Face(rim).extrude(V(0,0,SEAM-LAND)))

    cavity = rounded_floor(box(-21,-62.5,-13.5,42,125,55),-13.5,7)
    tub = outer.cut(cavity)
    # The common opening contains both mirrored encoder envelopes.
    for x,z,r in [(0,0,13.3),(-16,16,1.8),(16,16,1.8)]:
        tub = tub.cut(Part.makeCylinder(r,140,V(x,-70,z),Y))
    for sign in (-1,1):
        slot = box(-10,62 if sign>0 else -66,6,20,4,15.5)
        tub = tub.cut(slot.makeFillet(1.5,[e for e in slot.Edges if e.BoundBox.YLength>3]))
    seats = seed.common(box(-21,-31,-13.5,42,62,13.5)).common(lower)
    tub = tub.fuse(seats)
    for sign in (-1,1):
        # Support each centered tongue with a symmetric rib and a 45° haunch.
        points = [V(-16,sign*y,z) for y,z in [(51,35),(62.6,35),(62.6,23.4)]]
        brace = Part.Face(Part.makePolygon(points+[points[0]])).extrude(V(32,0,0))
        shelf = box(-16,51 if sign>0 else -63,34.5,32,12,3.5)
        vertices = [V(x,sign*51,z) for x,z in
                    [(-16,37),(16,37),(16,38),(2.75,51),(-2.75,51),(-16,38)]]
        rib = Part.Face(Part.makePolygon(vertices+[vertices[0]])).extrude(Y*(3.7*sign))
        tab = box(-2.75,54.5 if sign>0 else -68,35,5.5,13.5,16)
        bore = Part.makeCylinder(1.8,10,V(-5,sign*61.5,45),V(1,0,0))
        tub = tub.fuse(brace).fuse(shelf).fuse(rib).fuse(tab).cut(bore)
    tub = tub.removeSplitter()
    assert tub.isValid() and len(tub.Solids)==1
    return tub

def centered_joint(frame):
    """Rebuild just the two lower sockets in the electronics construction frame."""
    stock = Part.Face(section(AXLE_X,0,38,48,136,8)).extrude(V(0,0,14))
    for sign in (-1,1):
        y = sign*61.5
        block = box(-23,55 if sign>0 else -69,38,35,14,14)
        frame = frame.fuse(stock.common(block)).removeSplitter()
        # Rear tongue face is the bearing datum. Allow 0.3 at front and above.
        slot = box(-.75,54.9 if sign>0 else -69,37.9,5.8,14.1,13.4)
        def bore(x,r,length):
            return Part.makeCylinder(r,length,V(x,y,45),V(1,0,0))
        access = box(-23,y if sign>0 else -69,39.5,16.75,7.5,11)
        frame = frame.cut(slot).cut(bore(-23,5.5,16.75)).cut(access)
        frame = frame.cut(bore(-7,1.8,8)).cut(bore(4.75,4.8,9))
    return frame.removeSplitter()
