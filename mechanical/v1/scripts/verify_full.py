"""Audit all saved V1 solids, including the reserved wire volumes. No CAD writes."""
import FreeCAD as App
import Part
from itertools import combinations
from pathlib import Path
from collections import Counter
import sys
import json

V = App.Vector
ROOT = Path(__file__).resolve().parents[1]
KNOWN = {'LeftPlateRearNut':6.098, 'LeftPlateFrontNut':.522,
         'RightPlateRearNut':.522, 'RightPlateFrontNut':.522}


def audit(file):
    doc = App.openDocument(str(file))
    doc.recompute()
    assert all(Path(d.FileName).resolve().is_relative_to(file.parents[1])
               for d in App.listDocuments().values())
    for d in App.listDocuments().values():
        assert all(o.isValid() for o in d.Objects), d.Name
    assert doc.Chassis.LinkedObject.Document.Layout.Separation.Value == 0
    assert doc.CarrierLayout.TopOffset.Value == 0
    records = []
    for root in doc.Objects:
        if not hasattr(root, 'Shape'):
            continue
        assert root.Visibility and root.Shape.isValid(), root.Name
        if root.Name in ('Fasteners','Chassis','LeftDrive','RightDrive'):
            assert root.LinkPlacement.isIdentity()
            parts = [o for o in root.LinkedObject.Group if hasattr(o,'Shape')]
        elif root.Name == 'WireSpace':
            assert root.LinkPlacement.isIdentity()
            parts = [o for g in root.LinkedObject.Group for o in g.Group]
        else:
            parts = [root]
        before = len(records)
        for obj in parts:
            assert obj.Visibility and obj.Shape.isValid(), obj.Name
            for i,s in enumerate(obj.Shape.Solids):
                assert s.isValid() and s.Volume > 0, obj.Name
                records.append((root.Name, obj.Name, i, s, s.optimalBoundingBox(False)))
        assert len(records)-before == len(root.Shape.Solids)
    counts = Counter(r[0] for r in records)
    print('Counts', counts, flush=True)
    assert len(records)==195 and counts['WireSpace']==21
    tests = 0
    hits = []
    for a,b in combinations(records,2):
        if not a[4].intersect(b[4]):
            continue
        tests += 1
        common = a[3].common(b[3])
        assert common.isValid(),(a[:3],b[:3])
        if common.Solids:
            hits.append((a[1],a[2],b[1],b[2],round(common.Volume,6)))
            print('Intersection',hits[-1],flush=True)
    print('Booleans',tests,flush=True)
    assert len(hits)==4
    for a,i,b,j,v in hits:
        assert a=='Base' and abs(v-KNOWN[b])<.001
    assert {h[2] for h in hits}==set(KNOWN)
    return doc, records, dict(solids=counts,pairs=len(records)*(len(records)-1)//2,
                              booleans=tests,overlaps_mm3=hits)


if __name__=='__main__':
    doc, records, report = audit(Path(sys.argv[1]).resolve() if len(sys.argv)>1 else ROOT/'assembly/V1_Full.FCStd')
    print(json.dumps(report,indent=2))
