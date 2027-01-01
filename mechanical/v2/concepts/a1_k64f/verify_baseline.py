"""Check the saved baseline independently of rendering and GUI availability."""
from retain import *
import Mesh
assert baseline
out=Path('../../baseline')
doc=load(out/'A1-E.FCStd')
assert set(data)=={o.Name for o in doc.Objects}
for o in doc.Objects:
 a=o.Shape
 t=compound(o.Name)
 assert a.isValid() and len(a.Solids)==len(t.Solids),o.Name
 assert abs(a.Volume-t.Volume)<.001 and (a.BoundBox.Center-t.BoundBox.Center).Length<.0001,o.Name
 assert list(o.Palette)==[c for s,c in data[o.Name]],o.Name
for name in ('audit','service'):
 report=json.loads((out/(name+'.json')).read_text())
 assert report['solid_pairs']>0 and not report.get('interferences',report.get('overlaps',True))
parts=load(out/'PrintedParts.FCStd')
manifest=json.loads((out/'manifest.json').read_text())
assert len(parts.Objects)==11 and len(manifest)==16
for file,info in manifest.items():
 m=Mesh.Mesh(str((out/file).resolve()))
 assert m.isSolid() and m.countComponents()==1 and not m.hasNonManifolds() and not m.hasSelfIntersections(),file
 assert abs(m.Volume-info['volume_mm3'])<.001 and info['passed'],file
 if file.startswith('prints/'):
  t=parts.getObject(Path(file).stem[3:]).Shape
  assert t.isValid() and abs(m.Volume/t.Volume-1)<.002,file
r=Part.read(str((out/'Middle.step').resolve()))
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
sweep=C([Part.makeCylinder(1.15,(q-p).Length,p,q-p) for p,q in zip(pts,pts[1:])])
for o in doc.Objects:
 if o.Shape.BoundBox.intersect(sweep.BoundBox):
  assert sweep.common(o.Shape).Volume<.001,o.Name
print('F1 lead probe through the battery passage passed.')
