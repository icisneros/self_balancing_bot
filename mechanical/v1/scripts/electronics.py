"""Install the V1 electronics in the carrier document. All dimensions in mm."""
from carrier import App, ROOT, PACKAGE, length
from battery import Part, V
import Mesh

SOURCE = ROOT.parent/'common/source/electronics'
X = V(1, 0, 0)
# Coordinates in each board: depth out from foam, across, down from top.
def box(x, u, v, d, w, h):
    return Part.makeBox(d, w, h, V(x, u, -v-h))


def pin(x, u, v, r, d):
    return Part.makeCylinder(r, d, V(x, u, -v), X)


def group(doc, key, label, x, u, v):
    g = doc.addObject('App::Part', key)
    g.Label = label
    doc.Electronics.addObject(g)
    for axis, expr in zip('xyz', (x, u, '-(' + v + ')')):
        g.setExpression('Placement.Base.' + axis, expr)
    return g


def feature(g, name, color, *solids):
    f = g.Document.addObject('Part::Feature', name)
    f.Shape = Part.makeCompound(list(solids))
    f.addProperty('App::PropertyString', 'Finish', 'Appearance')
    f.Finish = color
    g.addObject(f)
    assert f.Shape.isValid() and f.Shape.Solids, name
    return f


def pcb(width, height, holes):
    # Small bevel on the upper outer corner.
    pts = [V(0,u,-v) for u,v in [(0,0),(width-1.52,0),(width,1.52),
                                  (width,height),(0,height),(0,0)]]
    board = Part.Face(Part.makePolygon(pts)).extrude(X*1.6)
    for u,v in holes:
        board = board.cut(pin(-1,u,v,1.651,4))
    return board


GOLD, SILVER, DARK = 'd8a341', 'b7c4cf', '2a3545'
BLUE, AZURE = '17528b', '219dd4'
U = 'BoardLayout.ShieldAcross - 34.29 mm'
D = 'BoardLayout.ShieldDown - 26.67 mm'
STAND = 'BoardLayout.BoardStandoffHeight'


def stack(doc):
    p = doc.BoardLayout
    # Register to the USB cutout. Keep both boards on the same header axes.
    p.ShieldAcross = 38.29
    p.ShieldDown = 34.192
    length(p, 'StackPitch', 11.5, 'Mounting', 'Assumed underside-to-underside spacing')
    length(p, 'PinProjection', 8.5, 'Mounting', 'Estimated above shield face including plastic')
    mounts = [(15.24,2.54),(13.97,50.8),(66.04,17.78),(66.04,45.72)]
    supports = group(doc, 'Supports', 'Brass standoffs and adhesive allowance', '0 mm', U, D)
    for u,v in mounts:
        obj = doc.addObject('Part::Prism', 'Standoff')
        obj.Polygon = 6
        obj.Circumradius = 2.5
        obj.Placement = App.Placement(V(0,u,-v), App.Rotation(V(0,1,0),90))
        obj.setExpression('Height', STAND)
        obj.addProperty('App::PropertyString','Finish')
        obj.Finish = GOLD
        supports.addObject(obj)

    red = group(doc, 'RedBoard', 'SparkFun RedBoard', STAND, U, D)
    feature(red, 'RedPCB', 'c2333d', pcb(68.58,53.34,mounts))
    # Extract socket and header extents from separate shells of the detailed mesh.
    bounds = [c.BoundBox for c in Mesh.Mesh(str(SOURCE/'redboard.stl')).getSeparateComponents()]
    usb, = [b for b in bounds if b.XMin < -.8 and b.YLength > 9 and b.ZLength > 3]
    socket = box(1.6,usb.XMin,53.34-usb.YMax,usb.ZMax-.8,usb.XLength,usb.YLength)
    feature(red, 'UsbSocket', SILVER, socket.cut(box(2.2,-1,10.6,2.6,6,7.75)))
    feature(red, 'Reset', DARK, box(1.6,1,1.2,3,5,5))
    feature(red, 'ICSP', DARK, box(1.6,61.28,21.59,9.66,6.985,7.62))
    headers = [b for b in bounds if b.XLength > 15 and 2 < b.YLength < 3 and b.ZLength > 7]
    assert len(headers) == 4
    for b in headers:
        # Combined engaged pin and socket envelope, reaching the shield underside.
        h = doc.addObject('Part::Box', 'MatedHeader')
        h.Placement = App.Placement(V(1.6,b.XMin,b.YMin-53.34),App.Rotation())
        h.Width, h.Height = b.XLength,b.YLength
        h.setExpression('Length','BoardLayout.StackPitch - 1.6 mm')
        h.addProperty('App::PropertyString','Finish')
        h.Finish = DARK
        red.addObject(h)

    shield = group(doc,'MotorShield','Adafruit Motor Shield v2.3 | envelope',
                   STAND + ' + BoardLayout.StackPitch',U,D)
    feature(shield,'ShieldPCB',BLUE,pcb(68.58,53.34,mounts))
    feature(shield,'MotorOutputs',AZURE,box(1.6,-1,10,8,8,25),box(1.6,61,20,8,8,25),
            box(1.6,18,46,8,10,7))
    feature(shield,'TerminalScrews',SILVER,
            *[pin(9.6,u,v+5*i,1.65,.25) for u,v,n in [(3,12.5,5),(65,22.5,5),(20.5,49.5,1),(25.5,49.5,1)]
              for i in range(n)])
    feature(shield,'Capacitors',SILVER,*[pin(1.6,u,v,2.8,6) for u,v in [(4,6),(4,40),(35,31),(56,26)]])
    feature(shield,'Drivers',DARK,box(1.6,10,17,1.7,5,10),box(1.6,53,32,1.7,5,10),
            box(1.6,30,18,1.5,10,6))
    feature(shield,'AngledSockets',DARK,box(1.6,17,1.3,3.5,46,8.5),
            box(1.6,29,48,3.5,15,9),box(1.6,49,48,3.5,14,9))
    feature(shield,'ServoBase',DARK,box(1.6,1,0,2.5,8,3))
    for u in (2.46,5,7.54):
        for v in (.75,2.25):
            rod = doc.addObject('Part::Box','ServoPin')
            rod.Placement = App.Placement(V(4.1,u-.32,-v-.32),App.Rotation())
            rod.Width = rod.Height = .64
            rod.setExpression('Length','BoardLayout.PinProjection - 2.5 mm')
            rod.addProperty('App::PropertyString','Finish')
            rod.Finish = GOLD
            shield.addObject(rod)


def sensors(doc):
    p = doc.BoardLayout
    length(p,'ImuBond',.7,'Mounting','Assumed effective glue thickness')
    length(p,'RadioBond',.5,'Mounting','Assumed effective glue thickness')
    adhesive = group(doc,'Adhesive','Effective glue pads','0 mm','0 mm','0 mm')
    for key, bond, w, h in [('IMU','ImuBond',12,8), ('Bluetooth','RadioBond',10,26)]:
        pad = doc.addObject('Part::Box',key + 'Pad')
        pad.Width, pad.Height = w, h
        pad.setExpression('Length','BoardLayout.' + bond)
        pad.setExpression('Placement.Base.y',f'BoardLayout.{key}Across - Width / 2')
        pad.setExpression('Placement.Base.z',f'-BoardLayout.{key}Down - Height / 2')
        pad.addProperty('App::PropertyString','Finish')
        pad.Finish = 'f2c985'
        adhesive.addObject(pad)
    imu = group(doc,'IMU','MPU6050 | holes up, header down','BoardLayout.ImuBond',
                'BoardLayout.IMUAcross','BoardLayout.IMUDown')
    imu.addProperty('App::PropertyString','AxisReference')
    imu.AxisReference = 'Sensor X up (+Z), Y toward USB (-Y), Z out (+X). Confirm electrically.'
    solids = sorted(Part.read(str(SOURCE/'MPU6050.step')).Solids,key=lambda s:-s.Volume)
    # Retain vendor board, holes and populated face. Replace straight connector.
    b = solids[0].BoundBox
    placement = App.Placement(V(-b.YMin,b.Center.x,-b.Center.z),App.Rotation(V(0,0,1),-90))
    for s in solids:
        s.Placement = placement.multiply(s.Placement)
    feature(imu,'ImuPCB',BLUE,solids[0])
    parts = [s for s in solids[9:] if s.BoundBox.XMin >= b.YLength-1e-6]
    feature(imu,'ImuDevices',DARK,*parts)
    feature(imu,'ImuElbow',DARK,box(b.YLength,-10.16,5.6,2.54,20.32,2.54))
    feature(imu,'ImuPins',GOLD,*[box(2.1,-9.21+2.54*i,8.14,.64,.64,5.5) for i in range(8)])
    radio = group(doc,'Bluetooth','HC-05 | envelope, antenna up','BoardLayout.RadioBond',
                  'BoardLayout.BluetoothAcross','BoardLayout.BluetoothDown')
    feature(radio,'RadioPCB',BLUE,box(0,-8,-19,1.6,16,38))
    feature(radio,'RadioModule','21765b',box(1.6,-6.5,-19,1,13,27))
    feature(radio,'Antenna',GOLD,*[box(2.6,-5+i*2,-18,.1,.55,4) for i in range(6)],
            *[box(2.6,-4.45+i*2,-18 if i%2 else -14.55,.1,1.45,.55) for i in range(5)])
    feature(radio,'RadioIC',DARK,box(2.6,-4,-10,1.4,8,8),box(1.6,-3,10,1.5,6,3))
    feature(radio,'RadioElbow',DARK,box(1.6,-7.62,16,2.54,15.24,2.54))
    feature(radio,'RadioPins',GOLD,*[box(2.4,-6.67+i*2.54,18.54,.64,.64,6) for i in range(6)])


def build():
    doc = App.openDocument(str(PACKAGE))
    assert not doc.getObject('RedBoard'), 'Build on the phase 4.3 package'
    stack(doc)
    sensors(doc)
    doc.recompute()
    for o in doc.Objects:
        assert o.isValid(), (o.Name,o.State)
    for o in doc.Electronics.Group:
        if hasattr(o, 'Shape'):
            print(o.Name,o.Shape.BoundBox)
    doc.save()


if __name__ == '__main__':
    build()
