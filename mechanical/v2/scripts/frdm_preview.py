"""Render a packaging comparison using the existing FreeCAD solid renderer."""
import FreeCAD as A
import views
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

out = Path(__file__).resolve().parents[1] / 'components'
d = A.openDocument(str(out/'FRDM_Stack.FCStd'))
body = d.K64F.Group + d.AGM01.Group
canvas = Image.new('RGB',(1440,910),'white')
draw = ImageDraw.Draw(canvas)


def label(x,y,text,size=24,color='#15304a',bold=False):
    face = 'Arial Bold' if bold else 'Arial'
    font = ImageFont.truetype('/System/Library/Fonts/Supplemental/'+face+'.ttf',size)
    draw.text((x,y),text,font=font,fill=color)


def show(objects,direction,area):
    views.items = [views.mesh(o.Shape,o.Tint) for o in objects]
    img = views.render(direction,0,scale=15)
    x,y,w,h=area
    img.thumbnail((w,h),Image.Resampling.LANCZOS)
    canvas.paste(img,(x+(w-img.width)//2,y+(h-img.height)//2))


label(50,32,'FRDM-K64F  +  AGM01',42,bold=True)
label(52,91,'V2    /    Packaging study     •     Estimated dimensions in mm',22,'#37617a')
draw.line((50,140,1390,140),fill='#bbcad4',width=2)
show(body,(.83,-1.32,.95),(40,169,780,550))
show(body+d.Clearances.Group[:4],(1,0,.04),(865,188,490,213))
label(869,416,'J26 OpenSDA        Ethernet         J22 power',20,bold=True)
label(870,450,'USB plug envelopes shown in teal',19,'#37617a')
show(body+d.StraightJumpers.Group,(0,-1,.02),(840,500,535,275))
label(866,783,'Straight jumper clearance in pink',20,bold=True)
label(50,758,'Stock stack',26,bold=True)
label(50,802,'Estimated 31.9 mm including feet, before wiring.',23)
label(50,843,'Verify board separation and cable bends on the actual hardware.',20,'#37617a')
canvas.save(out/'FRDM_Stack.png')
