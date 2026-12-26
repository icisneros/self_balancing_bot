"""Verify the shared passage and render its cutaway in Rev 12 assembly coordinates."""
import views as v
from rebuild import cable_port,box,root,folder
from rebuild import rounded
from PIL import Image,ImageDraw,ImageFont
import json
d=v.App.openDocument(str(folder/'B2_Service.FCStd'))
# Include the entire seam and the approach on each side. The power route
# intentionally occupies the aperture. Keep all installed physical objects.
probe=rounded(5,-53,135,13,106,13,2.5)
assert abs(cable_port().common(probe).Volume-cable_port().Volume)<.001
parts=[o for o in d.Objects if hasattr(o,'Tint') and o.Name!='FromPack']
hits=[o.Name for o in parts if probe.BoundBox.intersect(o.Shape.BoundBox) and probe.common(o.Shape).Volume>.001]
assert not hits,hits
for n in ('CrownFrame','BatteryFace','Frame','SeatedCover'):
    s=d.getObject(n).Shape
    assert s.isValid() and len(s.Solids)==1
report=dict(span_mm=106,depth_mm=13,corner_radius_mm=2.5,z_test_mm=[135,148],
            area_mm2=round(probe.Volume/13,2),excluded_route='FromPack',intrusions=hits)
(root/'analysis/Port.json').write_text(json.dumps(report,indent=2)+'\n')
im=Image.new('RGB',(2200,1030),'white')
draw=ImageDraw.Draw(im)
def label(x,y,msg,size):
    draw.text((x,y),msg,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',size),fill='#163b50',anchor='mm')
for i in (0,1):
    v.items=[]
    for name,color in [('CrownFrame','65c2ae'),('BatteryFace','38526e')]:
        a=d.getObject(name).Shape.common(box(-30,-80,141,60,160,5))
        if i and name=='BatteryFace':a.translate(v.App.Vector(20,0,0))
        n,g,m,c=v.mesh(a,color)
        v.items.append((n,g,m*2.5,c))
    picture=v.render((.001,0,1) if not i else (.45,.16,1),0)
    picture.thumbnail((1040,700),Image.Resampling.LANCZOS)
    x=550+1100*i
    im.paste(picture,(x-picture.width//2,490-picture.height//2))
    label(x,80,['Closed   /   Top view','Hatch moved forward 20 mm'][i],46)
    label(x,898,['106 × 13 mm   •   R2.5 corners','Mint crown   /   Navy hatch lip'][i],37)
label(1100,986,'B2 Rev 12    •    Floor section at Z 141–146 mm    •    Front toward bottom',33)
im.save(root/'documentation'/'CablePort.png')
