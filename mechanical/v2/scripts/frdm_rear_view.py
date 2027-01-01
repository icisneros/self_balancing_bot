"""Installed view and USB access study rendered from reopened FreeCAD parts."""
import FreeCAD as A
import views
from frdm_stack import V,out
from PIL import Image,ImageDraw,ImageFont

d=A.openDocument(str(out/'FRDM_Rear.FCStd'))
stack=A.openDocument(str(out/'FRDM_Stack.FCStd'))
page=Image.new('RGB',(1500,900),'white')
draw=ImageDraw.Draw(page)
ink='#1a3445'
teal='#00797b'


def title(x,y,t,h=24,color=ink,bold=False):
    f='Arial Bold' if bold else 'Arial'
    draw.text((x,y),t,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/'+f+'.ttf',h),fill=color)


items=[views.mesh(o.Shape,o.Tint) for o in d.Objects if o.Name not in ('K64F','AGM01','Cover')]
for o in stack.K64F.Group+stack.AGM01.Group:
    if o.Name=='Feet':continue
    s=o.Shape.copy()
    s.Placement=A.Placement(V(-14,29.05,128),A.Rotation(V(0,-1,0),V(0,0,-1),V(1,0,0),'ZXY')).multiply(s.Placement)
    items.append(views.mesh(s,o.Tint))
# Renderer uses local Z as up. Rotate installed model for a side view.
def picture(azimuth,elevation,x,y,w,h):
    import numpy as np
    co,si=np.cos(elevation),np.sin(elevation)
    ca,sa=np.cos(azimuth),np.sin(azimuth)
    views.items=items
    im=views.render((ca*co,sa*co,si),0,scale=7)
    im.thumbnail((w,h),Image.Resampling.LANCZOS)
    page.paste(im,(x+(w-im.width)//2,y+(h-im.height)//2))


title(48,30,'Rear-mounted control stack',43,bold=True)
title(50,91,'B2 Rev 13   /   Fit study with the front cover removed',24,teal)
draw.line((50,140,1450,140),fill='#c2d3d9',width=2)
picture(-.36,.29,25,166,970,606)
picture(-1.39,.18,1000,168,455,390)
title(1010,576,'J26 programming access',28,ink,True)
title(1010,625,'The teal block shows the space',23)
title(1010,657,'a slim cable needs for insertion.',23)
title(1010,705,'12.55 mm recess from outer face',23,teal,True)
title(50,790,'5 mm standoffs     /     1.5 mm PCB edge gap     /     2.19 mm adapter clearance',26,ink,True)
title(50,844,'Estimated board geometry. Radio plate is provisional. Motor shield, retaining hardware and wiring are omitted.',22)
page.save(out/'FRDM_Rear.png')
