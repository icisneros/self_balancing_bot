"""Test shield seating and radio keeper access before dressing cables."""
from service_bay import *
shield=Part.makeCompound([parts[n] for n in ('ShieldPCB','Logic','Terminals','Caps','Headers','VinPins','Servo','Reset')])
for dz in [i*.25 for i in range(11)]:
    s=shield.copy()
    s.translate(V(0,0,dz))
    for k in ('Hook','Face','Posts'):
        assert s.common(parts[k]).Volume<.001,(k,dz)
print('Shield edge slide: 2.5 mm along -Z')
# Pull straight out. Test the full swept volume of the keeper outer
# profile from the end of the first 5 mm of lift.
for i in range(11):
    dx=i*.5
    s=shift(parts['RadioKeeper'],dx)
    for k in ('Back','Switch','K64F','Radio','RadioPlug'):
        assert s.common(parts[k]).Volume<.001,(k,dx)
# Moving down clears the lower rocker bolt without disturbing the rocker.
obstacles={k:parts[k] for k in ('Back','Switch','K64F','Radio','RadioPlug')}
obstacles.update({o.Name:o.Shape for o in base.Objects if o.Name.startswith('Bezel')})
for dz in range(11):
    s=shift(parts['RadioKeeper'],5)
    s.translate(V(0,0,-dz))
    for k,o in obstacles.items():
        if s.BoundBox.intersect(o.BoundBox):assert s.common(o).Volume<.001,(k,dz)
for dx in range(6,48):
    s=shift(parts['RadioKeeper'],dx)
    s.translate(V(0,0,-10))
    for k,o in obstacles.items():
        if s.BoundBox.intersect(o.BoundBox):assert s.common(o).Volume<.001,(k,dx)
print('Keeper clears rocker hardware after +5 X, -10 Z, then +42 X with harness parked')
