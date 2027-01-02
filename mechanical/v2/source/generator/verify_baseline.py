"""Check the saved baseline independently of rendering and GUI availability."""
from assembly import *
import Mesh,assembly_tree
out=Path('../baseline')
doc=load(out/'assembly.FCStd')
components=assembly_tree.components(data)
features=[o for o in doc.Objects if o.TypeId in ('Part::Feature','App::Link')]
assert set(components)=={o.Name for o in features}
def check_tree(objects,branch):
 if isinstance(branch,str):
  assert [o.Name for o in objects]==branch.split()
  return [o.Name for o in objects]
 assert [o.Label for o in objects]==list(branch)
 return [name for o in objects for name in check_tree(o.Group,branch[o.Label])]
assert sorted(check_tree(doc.RootObjects,assembly_tree.TREE))==sorted(components)
for side,sign in (('Left',1),('Right',-1)):
 for suffix in ('Wheel','Hub','WheelHardware','Motor','MotorPlate','MotorScrews','PlateHardware','RetainerHardware'):
  part=doc.getObject(side+suffix)
  assert sign*part.Shape.optimalBoundingBox(False).Center.y>0,part.Name
for o in features:
 a=o.Shape
 t=installed(C([s for s,c in components[o.Name]]))
 assert a.isValid() and len(a.Solids)==len(t.Solids),o.Name
 assert abs(a.Volume-t.Volume)<.001 and (a.BoundBox.Center-t.BoundBox.Center).Length<.0001,o.Name
 assert list(o.Palette)==[c for s,c in components[o.Name]],o.Name
# Closed bay behind the front rail, then the deeper region above it.
for probe in (b(-16.5,-53,180,32.5,106,41), b(-16.5,-53,182,37.5,106,39),
              b(-21,-40,180,24,80,2.5)):
 for wall in (doc.Crown,doc.Hatch):
  assert probe.common(wall.Shape).Volume<.001,wall.Name
# Provisional NHX body at the Rev E envelope center height, against the strap bridge.
nhx=b(-16.5,-32.5,185,13,65,33)
for obstacle in (doc.Crown,doc.Hatch,doc.PCMReserve,doc.PackBands):
 assert nhx.common(obstacle.Shape).Volume<.001,obstacle.Name
assert b(-16.5,-32.5,185,50,65,33).common(doc.Crown.Shape).Volume<.001
for name in ('audit','service'):
 report=json.loads((out/(name+'.json')).read_text())
 assert report['solid_pairs']>0 and not report.get('interferences',report.get('overlaps',True))
parts=load(out/'printed_parts.FCStd')
# Both entry points must resolve the same live Body, including after relocation.
for name,body in bodies.items():
 for link in (doc.getObject(name),parts.getObject(body.Name)):
  assert link.TypeId=='App::Link' and link.LinkedObject==body and link.LinkTransform,name
  assert abs(link.Shape.Volume-body.Shape.Volume)<.001,name
  assert (link.Shape.Solids[0].CenterOfMass-body.Shape.Solids[0].CenterOfMass).Length<.0001,name
# Check the installed seam independently of the overall STL bounding box.
# The key tips alone reached ±68 on the old, narrower bucket.
saved_tub=parts.MotorTub.Shape
assert abs(saved_tub.Volume-doc.MotorTub.Shape.Volume)<.001
seam=saved_tub.common(b(-30,-75,37,60,150,.9)).optimalBoundingBox(False)
assert all(abs(a-bb)<.001 for a,bb in zip(
 (seam.XMin,seam.XMax,seam.YMin,seam.YMax),(-24,24,-68,68)))
for sign in (-1,1):
 assert saved_tub.isInside(V(6,sign*67.9,37),1e-6,False)
 assert saved_tub.isInside(V(-14,sign*67.9,37),1e-6,False)
# Check the entire solid, including apertures, braces and locating tongues.
reflection=saved_tub.mirror(V(),X)
assert saved_tub.cut(reflection).Volume<.001
assert abs(doc.Spine.Shape.optimalBoundingBox(False).XMin+24)<.001
assert abs(doc.LeftWheel.Shape.optimalBoundingBox(False).Center.x)<.001
body=saved_tub.common(b(-30,-70,-17,60,140,39)).optimalBoundingBox(False)
assert abs(body.XMin+24)<.001 and abs(body.XMax-24)<.001
for plate in (parts.LeftMotorPlate,parts.RightMotorPlate):
 assert abs(plate.Shape.Volume-doc.getObject(plate.Name).Shape.Volume)<.001
 size=plate.Shape.optimalBoundingBox(False)
 assert abs(size.XLength-45)<.001 and abs(size.ZMin+14.5)<.001
manifest=json.loads((out/'manifest.json').read_text())
assert len(parts.Objects)==11 and len(manifest)==16
expected={'assembly.FCStd','printed_parts.FCStd','middle_module.step','manifest.json',
          'audit.json','service.json','open_bay.png','assembly_overview.png','README.md'}
actual={p.relative_to(out).as_posix() for p in out.rglob('*') if p.is_file()}
actual.update('../stl_files/'+p.relative_to(out.parent/'stl_files').as_posix()
              for p in (out.parent/'stl_files').rglob('*') if p.is_file())
assert actual==expected|set(manifest),actual^(expected|set(manifest))
assert {file for file in manifest if file.startswith('samples/')}=={
 'samples/'+name+'.stl' for name in ('control_bay','fuse_seat','power_seat','radio_seat','regulator_seat')}
assert sorted(Path(file).name[:3] for file in manifest if file.startswith('../stl_files/'))==[
 f'{i:02}_' for i in range(1,12)]
for file,info in manifest.items():
 m=Mesh.Mesh(str((out/file).resolve()))
 assert m.isSolid() and m.countComponents()==1 and not m.hasNonManifolds() and not m.hasSelfIntersections(),file
 assert abs(m.Volume-info['volume_mm3'])<.001 and info['passed'],file
 if file.startswith('../stl_files/'):
  t=parts.getObject(Path(file).stem[3:].title().replace('_','')).Shape
  assert t.isValid() and abs(m.Volume/t.Volume-1)<.002,file
r=Part.read(str((out/'middle_module.step').resolve()))
assert r.isValid() and len(r.Solids)==5
for name in ['MiddleFrame','MiddleCover','BluetoothBridge','RegulatorBridge','RockerKeeper']:
 s=parts.getObject(name).Shape.Solids[0]
 assert any(abs(t.Volume/s.Volume-1)<1e-6 and (t.CenterOfMass-s.CenterOfMass).Length<.001 for t in r.Solids),name
print('Verified saved A1-E documents, 5 STEP solids, 11 printed parts and 5 test pieces.')
# Trial supply lead from upper end of F1, via the positive-Y part of the port.
# Two 4 mm centerline bends and a 2.3 mm jacket are fit assumptions only.
y=rev.FUSE_Y
z0=rev.FUSE_Z+11
r=4.
pts=[V(-12,y,z0),V(-12,y,z0+.25)]
for i in range(1,13):
 t=i*math.pi/24
 pts.append(V(-12+r-r*math.cos(t),y,z0+.25+r*math.sin(t)))
for i in range(13):
 t=i*math.pi/24
 pts.append(V(6+r*math.sin(t),y,z0+.25+r*(2-math.cos(t))))
pts.append(V(10,y,188-rev.DROP+7))
sweep=installed(C([Part.makeCylinder(1.15,(q-p).Length,p,q-p) for p,q in zip(pts,pts[1:])]))
for o in features:
 if o.Shape.BoundBox.intersect(sweep.BoundBox):
  assert sweep.common(o.Shape).Volume<.001,o.Name
print('F1 lead probe through the battery passage passed.')
