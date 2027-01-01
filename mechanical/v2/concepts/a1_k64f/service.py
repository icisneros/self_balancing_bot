"""Cross-group static check plus seam, lid, tooling and harness probes."""
from retain import *
from itertools import combinations
assert baseline
n=0
bad=[]
def check(tag,a,g,seq=None):
 global n
 for j,(t,c) in enumerate(data[g] if seq is None else seq):
  if not a.BoundBox.intersect(t.BoundBox):continue
  n+=1
  v=a.common(t).Volume
  if v>.001:
   bad.append([tag,g,j,round(v,5)])
   print('hit',bad[-1],flush=True)
def probe(name,a,exclude=()):
 for h in data:
  if h not in exclude:check(name,a,h)
print('VM leads, terminal tools and tie threading',flush=True)
leads=[]
for y in (-4.167,-.667):
 t=Part.makeCylinder(1.2,15,V(-9.275,y,93.503))
 probe('VM',t)
 leads.append(t)
for i,(a,c) in enumerate(data['Terminals']):
 if i in (5,11,14,15):continue
 p=a.BoundBox.Center
 probe('terminal '+str(i),shaft(-3.35,p.y,p.z,1.5,50),('Door',))
for s in cuts[-10:]:
 q=s.BoundBox
 check('tie',b(-23,q.Center.y-.6,q.Center.z-1.6,6,1.2,3.2),'Spine')
for s in cuts:
 check('machining',s,'added supports',[(t,None) for t in boss])
print('passage',flush=True)
port=b(5,-53,181-rev.DROP,13,106,12.5)
port=port.makeFillet(2.5,[e for e in port.Edges if e.BoundBox.ZLength>12])
probe('port',port,('PackBands',))
for y in (-61.5,61.5):
 for z in (61,177-rev.DROP):
  probe('lid driver',shaft(18.31,y,z,3,43))
  probe('lid nut',b(4.75,y-3.5 if y>0 else y-23.5,z-3.5,2.65,27,7),('Clamps',))
 for z,x in [(45,-2.19),(196-rev.DROP,-2.69)]:
  probe('seam driver',shaft(x,y,z,3,45),('Door','Clamps','Hatch'))
for dx in (.3,1,3,5,10,16,25):
 probe('lid '+str(dx),shift(panel,x=dx),('Door','Clamps'))
for dz in (.5,3,6,12,20):
 check('upper',shift(compound('Crown'),z=dz),'Spine')
 check('lower',shift(back,z=dz),'Base',data['Base'][16:17])
for g in ('VMCap','BuckBridge','FuseSleeve'):
 for dx in (.5,2,6,12,20):
  for a,c in data[g]:
   probe(g+' lift',shift(a,x=dx),(g,'CapTie','FuseTies','BuckTie','Door','FuseLead'))
print('group pairs',n,flush=True)
boxes={g:bounds(g) for g in data}
for g,h in combinations(data,2):
 if not boxes[g].intersect(boxes[h]):continue
 for i,(a,c) in enumerate(data[g]):check(g+str(i),a,h)
metrics={'VM_exit_to_C1_mount':min(t.distToShape(a)[0] for t in leads for a in [back,compound('VMCap'),compound('CapTie')]),
 'closed_wire_gap':min(compound(g).distToShape(panel)[0] for g in ('Wire3','Wire4','Wire5','Wire6','Bends')),
 'bridge_fence':min(arch.distToShape(t)[0] for t in boss)}
metrics.update(AGM01_port=port.distToShape(data['AGM01'][4][0])[0],
               fuse_crown=compound('FuseSleeve').distToShape(compound('Crown'))[0],
               radio_bends_U1=compound('BendAllowance').distToShape(compound('Regulator'))[0],
               U1_switch=compound('U1PlugSpace').distToShape(compound('Switch'))[0],
               jack_lateral=compound('Controller').optimalBoundingBox(False).YMin-rev.RJ_LIMIT)
assert abs(compound('Crown').optimalBoundingBox(False).ZMax-(246-rev.DROP))<1e-4
assert abs(bounds('FuseSleeve').ZLength-22)<1e-5
print(n,metrics,bad,flush=True)
Path('../../baseline/service.json').write_text(json.dumps(dict(solid_pairs=n,interferences=bad,nominal_mm=metrics),indent=2)+'\n')
assert not bad and min(metrics.values())>0
