"""Verify the shared cable passage in Rev 13 assembly coordinates."""
from rebuild import A, cable_port, folder, root, rounded
import json

d=A.openDocument(str(folder/'B2_Service.FCStd'))
# Stop at the underside of the pack. Include the entire seam and the approach on each side. The power route
# intentionally occupies the aperture. Keep all installed physical objects.
probe=rounded(5,-53,135,13,106,12.5,2.5)
assert abs(cable_port().common(probe).Volume-cable_port().Volume*6.5/7)<.001
parts=[o for o in d.Objects if hasattr(o,'Tint') and o.Name!='FromPack' and o.Module!='Strap']
hits=[o.Name for o in parts if probe.BoundBox.intersect(o.Shape.BoundBox) and probe.common(o.Shape).Volume>.001]
assert not hits,hits
# The straps wrap under the pack and cross the rear edge of the opening locally.
strap=max(o.Shape.optimalBoundingBox().XMax for o in d.Objects if o.Name.startswith('Tie'))-5
assert strap<=1.51,strap
for n in ('CrownFrame','BatteryFace','Frame','SeatedCover'):
    s=d.getObject(n).Shape
    assert s.isValid() and len(s.Solids)==1
report=dict(span_mm=106,depth_mm=13,corner_radius_mm=2.5,z_test_mm=[135,147.5],
            area_mm2=round(probe.Volume/12.5,2),excluded_route='FromPack',strap_overlap_depth_mm=round(strap,3),intrusions=hits)
(root/'analysis/Port.json').write_text(json.dumps(report,indent=2)+'\n')
