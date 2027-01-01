"""Controller stack geometry for the upright layout."""
import FreeCAD as A, Part

V = A.Vector
# Replace these screening values with caliper readings before defining mounts.
KX, KY, KT = 82.55, 53.34, 1.60
AX, AY, AT = 58.42, 53.34, .062*25.4
OFFSET = 11.0
GAP, SOCKET, JACK, FOOT = 15.5, 13., 13.6, 4.5
BASE = KT + GAP
TOP = BASE + AT
P = 2.54
navy, orange, dark, silver, gold = '165591','e87428','283345','c0ccd4','dfad53'


def box(x,y,z,l,w,h):
    return Part.makeBox(l,w,h,V(x,y,z))


def pin(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,y,z))


def plate(x,z,l,w,t,r,holes):
    s = box(x,0,z,l,w,t)
    s = s.makeFillet(r,[e for e in s.Edges if e.BoundBox.ZLength > t-.01])
    return s.cut(Part.makeCompound([pin(a,b,z-1,d/2,t+2) for a,b,d in holes]))


def ag(x,y):
    # NXP ODB++ inches, viewed from above with USB edge to the right
    return OFFSET+(2.139-y)*25.4,(x+.273)*25.4


def model(d):
    groups, shapes = {}, {}
    def add(group,name,s,color=dark):
        if group not in groups:
            groups[group] = d.addObject('App::DocumentObjectGroup',group)
        if isinstance(s,list):
            s = Part.makeCompound(s)
        o = d.addObject('Part::Feature',name)
        groups[group].addObject(o)
        o.Shape = s
        o.addProperty('App::PropertyString','Tint','Study').Tint = color
        shapes[o.Name] = s
        return o

    k,a = 'K64F','AGM01'
    kh = [(x,y,3.2) for x in (12.7,67.3) for y in (3.55,49.79)]
    ah = [(*ag(x,y),3.175) for x in (0,1.55) for y in (0,1.98)]
    rows = [('J1',-.174,1.85601,8),('J2',-.174,.998,10),
            ('J9',1.728,.45374,8),('J10',1.728,1.35650,6)]
    tails, pads = [], []
    for ref,u,v,n in rows:
        x,y = ag(u,v)
        if u>0:
            x -= (n-1)*P
        dy = P if u<0 else -P
        lower = box(x-1.27,min(y,y+dy)-1.27,KT,n*P,2*P,SOCKET)
        upper = box(x-1.27,y-1.27,TOP,n*P,P,8.60)
        bores, slots = [], []
        for j in range(n):
            xx = x+j*P
            ah.append((xx,y,1.016))
            for yy in (y,y+dy):
                bores.append(box(xx-.55,yy-.55,KT+1,1.1,1.1,SOCKET))
                tails.append(pin(xx,yy,-2,.35,2))
            slots.append(box(xx-.61,y-.61,TOP+.5,1.22,1.22,9))
            pads.append(box(xx-.32,y-.32,TOP-10,.64,.64,10))
        add(k,{'J1':'K_J1','J2':'K_J2','J9':'K_J3','J10':'K_J4'}[ref],
            lower.cut(Part.makeCompound(bores)))
        add(a,'AG_'+ref,upper.cut(Part.makeCompound(slots)))
    add(k,'BluePCB',plate(0,0,KX,KY,KT,5.08,kh),navy)
    add(a,'OrangePCB',plate(OFFSET,BASE,AX,AY,AT,5.08,ah),orange)
    add(k,'UndersideSolder',tails,silver)
    add(a,'StackPins',pads,gold)
    add(k,'Feet',[pin(x,y,-FOOT,4,FOOT) for x,y in [(5,6),(5,47),(77,6),(68,46)]])
    add(k,'K64MCU',box(16,21,KT,15,15,1.5))
    add(k,'SDAController',box(53,12,KT,7,7,1.2))
    add(k,'CardSlot',box(42,19,-2,15,14,2),silver)
    for x,y,ref in [(3,3,'SW2'),(3,47,'SW3'),(75,1,'Reset')]:
        add(k,ref,box(x,y,KT,5,4,2),silver)
        add(k,ref+'Cap',pin(x+2.5,y+2,KT+2,1.3,1),'f4efe5')
    # Receptacles have open mouths. The plug envelopes start at the mating face.
    for ref,y in [('J22_Power',42.0),('J26_OpenSDA',11.3)]:
        add(k,ref,box(77,y-3.9,KT,7.5,7.8,3.1).cut(
            box(78,y-3.4,KT+.4,7,6.8,2.3)),silver)
        add(k,ref+'Tongue',box(78,y-2.6,KT+1.55,5,5.2,.55))
        add('Clearances',ref+'Plug',box(84.5,y-5.5,.15,18,11,6),'28a9ae')
        add('Clearances',ref+'Lead',box(102.5,y-2,.95,15,4,4),'52c8c8')
    add('Clearances','ResetAccess',pin(77.5,3,KT+3,2.5,20),'28a9ae')
    add(k,'Ethernet',box(64.5,18.45,KT,30,16.4,JACK).cut(
        box(80,20.4,KT+2,16,12.5,9.5)),silver)
    add(k,'EthernetContacts',[box(81,23+i,KT+2,9,.5,.35) for i in range(8)],gold)
    for name,u,v,w in [('FXOS8700',.777,1.150,3),('FXAS21002',.893,.538,4)]:
        x,y = ag(u,v)
        add(a,name,box(x-w/2,y-w/2,TOP,w,w,1.2))
    for name,u,v in [('J5',1.134,1.671),('J6',.648,.086),('J7',.648,.216)]:
        x,y=ag(u,v)
        add(a,name+'Shunt',box(x-1.27,y-1.27,TOP,P,3*P,8.72))
        add(a,name+'Tails',[pin(x,y+i*P,BASE-1.8,.38,1.8) for i in range(3)],silver)
    for x in (.284,1.284):
        for i in range(9):
            xx,yy=ag(x,1.248-.1*i)
            add(a,'BreakoutPad',pin(xx,yy,TOP,.84,.05).cut(pin(xx,yy,TOP,.5,.05)),gold)
    # Discrete wire keepouts, one representative straight jumper per edge.
    for label,u,v in [('Signal',-.174,1.85601),('Supply',1.728,.85374)]:
        x,y=ag(u,v)
        add('StraightJumpers',label+'Housing',box(x-1.25,y-1.25,TOP+8.60,2.5,2.5,12),'dc5474')
        add('StraightJumpers',label+'BendSpace',pin(x,y,TOP+20.64,.85,6),'dc5474')
    d.recompute()
    for g in ('Clearances','StraightJumpers'):
        groups[g].Visibility=False
    return shapes
