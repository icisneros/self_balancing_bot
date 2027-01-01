from retain import *
from itertools import combinations
bad=[]
tests=0
def test(a,b,g,h):
 global tests
 if not a.BoundBox.intersect(b.BoundBox):return
 tests+=1
 v=a.common(b).Volume
 if v>.001:
  print('INTERFERENCE',g,h,round(v,4),flush=True);bad.append([g,h,v])
def compare(g,s,h,t):
 for i,(a,_) in enumerate(s):
  for j,(b,_) in enumerate(t):test(a,b,g+str(i),h+str(j))
def check():
 # Broad-phase bounds followed by pairwise solid checks. The parent enclosure is unchanged except at the listed features.
 dz=rev.DROP if baseline else 0
 updates=[g for g in data if g not in orig or g in ('Controller','Regulator','Crown','PlugAllowance','BendAllowance')]
 print('Groups',updates,flush=True)
 for g,h in combinations(data,2):
  if not(g in updates or h in updates) or g in ('Spine','Door') or h in ('Spine','Door'):continue
  compare(g,data[g],h,data[h])
 print('Checking printed attachments',flush=True)
 for g,seq in data.items():
  if g in ('Spine','Door'):continue
  if g in updates and g not in ('Crown','CrownBolts','PackBands','PackLimit','Hatch','PackLiners','PCMReserve'):
   compare(g,seq,'wall',[(back,None)])
  else:compare(g,seq,'boss',[(x,None) for x in boss])

 print('Checking removals',flush=True)
 for g,h in [('ControlScrews','Controller'),('ShieldScrews','PCB'),('KeeperBolts','RadioBridge')]:
  for j,(a,_) in enumerate(data[g]):
   p=a.BoundBox.Center;r=2.85 if g=='KeeperBolts' else 2.25
   path=shaft(a.BoundBox.XMax,p.y,p.z,r,50)
   for k,seq in data.items():
    if k in ('Door','Clamps','Wire3','Wire4','Wire5','Wire6','MotorExits','Bends','PlugAllowance','BendAllowance'):continue
    for i,(t,c) in enumerate(seq):
     if g=='ControlScrews' and (k in ('Elbows','Housings','AGM01')):continue
     test(path,t,g+' approach '+str(j),k+str(i))
 for g in ('Regulator','U1PlugSpace','BuckTie','BuckBridge','Controller','Housings','Bends'):
  compare(g,data[g],'Cover',data['Door'])
 for h in ('BuckBridge','BuckTie','Switch','Spine','Controller','FuseLead','Door'):
  compare('U1 unplug',[(b(-12.44,bounds("U1PlugSpace").YMin,bounds("U1PlugSpace").ZMin,25,10.5,3),None)],h,data[h])
 # Battery envelope through open face after straps and hatch removed.
 for k in ['Crown','CrownBolts','Spine','PCMReserve']:
  compare('pack',[(b(-14.5,-38.5,193.5-dz,60,77,38),None)],k,data[k])
 # Front extraction of radio bridge with both screws out, motor exit reservations still in place.
 for g in ['Spine','Regulator','HC05','PlugAllowance','Controller','MotorExits','PCB','Terminals']:
  for q in (1,3,6,10,16,23,32):compare('bridge',[(shift(clip,x=q),None)],g,data[g])
 # Complete +X passage: the bridge below z=80.3 clears the wire ends laterally.
 lower=clip.common(b(-20,15,55,14,25,25.3))
 exits=bounds('MotorExits')
 assert lower.BoundBox.YMin>exits.YMax and exits.ZMax<80.3
 print('Lower finger Y gap',lower.BoundBox.YMin-exits.YMax,'upper arm Z gap',80.3-exits.ZMax)
 for a,c in data['PlugAllowance']:
  bb=a.BoundBox
  sweep=b(bb.XMin,bb.YMin,89,bb.XLength,bb.YLength,19)
  for g in ('RadioBridge','Regulator','Spine','Controller','BuckBridge'):compare('unplug',[(sweep,None)],g,data[g])
 # Socket approach from behind and cover-off service paths.
 for g in ('ControlNuts','RearNuts','KeeperNuts'):
  for a,c in data[g]:
   v=a.BoundBox.Center
   path=shaft(-44,v.y,v.z,4 if g=='KeeperNuts' else 3.9,22 if g=='KeeperNuts' else 22.65)
   for h in ['Spine','Base','CapTie','FuseTies','BuckTie']:
    compare('nut driver',[(path,None)],h,data[h])
 for g,neighbors in [('Controller',['Spine','FuseSleeve','FuseTies','BuckBridge','Regulator','Switch','CapTie','VMCap']),('HC05',['Spine','MotorExits','Terminals']),('Regulator',['Spine','Switch','Controller']),('PCB',['Spine','Base','VMCap','CapTie','HC05','RadioBridge'])]:
  for dx in (2,6,14,25,34):
   shapes=[(shift(a,x=dx),c) for a,c in data[g] if a.BoundBox.XMin+dx<14]
   for h in neighbors:compare(g+' out '+str(dx)+' ',shapes,h,data[h])
 gaps=dict(bridge_wall=clip.distToShape(back.common(b(-21,55,65,35,10,30)))[0],washer_land=min(a.distToShape(compound('Land'))[0] for a,c in data['ShieldScrewsWashers']),
           head_terminal=min(a.distToShape(compound('Terminals'))[0] for a,c in data['ShieldScrews']),
           bridge_U1=arch.distToShape(compound('Regulator'))[0],
           bridge_leads=lower.BoundBox.YMin-exits.YMax)
 # Check board internals and the swept J26 overmold (11 mm high by 6 deep).
 parts=data['Controller']
 for i,(a,c) in enumerate(parts):
  for j,(t,d) in enumerate(parts[:i]):test(a,t,'K64F '+str(i),'K64F '+str(j))
 usb=parts[8][0].BoundBox
 plug=b(usb.Center.x-3,-96,usb.Center.z-5.5,6,96+usb.YMin,11)
 for h in data:compare('J26 plug',[(plug,None)],h,data[h])
 jack=parts[10][0]
 gaps.update(J26_wall=plug.distToShape(back)[0],J13_wall=jack.distToShape(back)[0],
  J13_AGM_PCB=jack.distToShape(data['AGM01'][4][0])[0],
  J13_AGM_nearest=jack.distToShape(compound('AGM01'))[0])
 for i,(y,z) in enumerate(k64.mounts):
  for g in ('ControlPosts','ControlScrews','ControlNuts'):
   center=data[g][i][0].BoundBox.Center
   assert abs(center.y-y)+abs(center.z-z)<1e-6
  assert shaft(-23,y,z,1.44,11).common(back).Volume<.001
  assert shaft(-15,y,z,1.58,3).common(parts[0][0]).Volume<.001
  gaps['screw_%d_to_components'%i]=min(data['ControlScrews'][i][0].distToShape(t)[0] for t,c in parts[1:])
 print(gaps)
 print('Tests',tests,'errors',len(bad),flush=True)
 Path('../../baseline/audit.json' if baseline else 'audit.json').write_text(json.dumps(dict(mounts_yz_mm=k64.mounts,nominal_mm=gaps,solid_pairs=tests,overlaps=bad),indent=2)+'\n')
 assert not bad and min(gaps.values())>0
if __name__=='__main__':check()
