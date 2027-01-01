"""Render the selected assembly for the Phase 6 record. No assembly writes."""
import views as v
from views import mesh
from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
import json
import FreeCAD as App
dest=v.out.parent/'documentation'
d=App.openDocument(str(v.out/'B2_Service.FCStd'))
parts=[o for o in d.Objects if hasattr(o,'Tint')]
def bounds(group):
    b=App.BoundBox()
    for o in group:b.add(o.Shape.optimalBoundingBox(False))
    return [round(x,4) for x in (b.XMin,b.YMin,b.ZMin,b.XMax,b.YMax,b.ZMax)]
data={'objects':len(parts),'physical_envelope_without_routing':bounds([o for o in parts if o.Module!='Routing'])}
for n in ('MotorTub','Frame','SeatedCover','CrownFrame','BatteryFace','MotorRetainer','RigidTray','Battery','LeftWheel','RightWheel'):
    data[n]=bounds([d.getObject(n)])
print(data,flush=True)
(v.out.parent/'analysis/Rev13_bounds.json').write_text(json.dumps(data,indent=2)+'\n')
models=[]
for o in parts:
    if o.Name=='USBGripEnvelope':continue
    m=mesh(o.Shape,o.Tint)
    models.append((o.Name,o.Module,m[2],m[3]))
def shot(angle,mode):
    v.items=[]
    for n,g,m,c in models:
        if mode=='open' and g in ['Hatch','HatchClamps','Skin','Clamps']:continue
        if mode=='explode':
            if g in ['Clamps','HatchClamps','TrayClamps','Routing','UpperJoint','LowerJoint']:continue
            dx,dz={'Hatch':(114,56),'Crown':(0,56),'Strap':(55,56),'Cell':(55,56),
                   'Skin':(156,0),'Carrier':(73,0),'Plinth':(0,-59),'DriveRetainer':(0,-22),'DriveHardware':(0,-59),'RunningGear':(0,-59)}.get(g,(0,0))
            m=m+[dx,0,dz]
        v.items.append((n,g,m*1.55,c))
    return v.render(angle,0)
def sheet(name,w,h,views):
    im=Image.new('RGB',(w,h),'white')
    draw=ImageDraw.Draw(im)
    for i,(angle,mode,title) in enumerate(views):
        a=shot(angle,mode)
        a.thumbnail((w//len(views)-24,h-94),Image.Resampling.LANCZOS)
        x=int(w*(i+.5)/len(views))
        im.paste(a,(x-a.width//2,(h-80-a.height)//2))
        draw.text((x,h-40),title,fill='#155e69',anchor='mm',font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',39))
    im.save(dest.parent/'documentation'/name)
sheet('B2_Rev13.png',2280,1350,[((1,.67,.32),'closed','B2   /   Closed'),((1,-.24,.12),'open','Both panels removed')])
sheet('B2_Layout.png',2340,1470,[((.6,1,.35),'explode','Exploded view'),((0,1,.04),'closed','Left side   /   Rocker')])
