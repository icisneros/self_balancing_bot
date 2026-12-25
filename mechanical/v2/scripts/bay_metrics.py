"""Clear volume behind the shut door and through-hatch swept envelopes."""
from b2_recess import A,V,Part,box,out
def measure(d):
    r={}
    for name,doc in [('after',d)]:
        # Identical measurement window inside the wider bay, excluding the floor feed slot.
        region=box(-19,-53,145,42,106,51)
        walls=[doc.CrownFrame.Shape,doc.BatteryFace.Shape]
        r[name]={'void_mm3':round(region.Volume-sum(s.common(region).Volume for s in walls)),
                 'crown_plus_door_mm3':round(sum(s.Volume for s in walls))}
    r['bar_clearance_mm']=[]
    for y in [-32,32]:
        bend=Part.makeTorus(5.25,1,V(0,y,195.75),V(0,1,0)).common(box(-10,y-3,185,20,6,10.75))
        cord=Part.makeCompound([bend]+[Part.makeCylinder(1,40,V(x,y,195.75)) for x in (-5.25,5.25)])
        assert cord.common(d.CrownFrame.Shape).Volume<.001
        r['bar_clearance_mm'].append(round(cord.distToShape(d.CrownFrame.Shape)[0],3))
    r['unlined_trials']=[]
    for depth,width,height,x in [(26,90,33,-12.5),(30,80,36,-12.5),(22,96,35,-12.5),(36,86,38,-12.5),(36,86,38,-13.5)]:
        z=165.5-height/2
        body=box(x,-width/2,z,depth,width,height)
        sweep=box(x,-width/2,z,depth+85,width,height)
        r['unlined_trials'].append(dict(xyz=[depth,width,height],rear_x=x,
            insertion=bool(sweep.common(d.CrownFrame.Shape).Volume<.001),
            closed=bool(body.common(d.BatteryFace.Shape).Volume<.001 and body.common(d.CrownFrame.Shape).Volume<.001)))
    r['door_stop_to_leads_mm']=round(d.DoorPad.Shape.distToShape(d.BatteryHarness.Shape)[0],4)
    r['strap_to_roof_mm']=round(186-d.Tie.Shape.optimalBoundingBox().ZMax,3)
    r['bare_prism']={}
    for k,doc,depth,width,z,h in [('after',d,37.5,106,145,41)]:
        prism=box(-14.5,-width/2,z,depth,width,h)
        sweep=box(-14.5,-width/2,z,depth+85,width,h)
        r['bare_prism'][k]=[round(sweep.common(doc.CrownFrame.Shape).Volume,4),round(prism.common(doc.BatteryFace.Shape).Volume,4)]
    return r
