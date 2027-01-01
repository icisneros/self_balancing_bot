"""View both inside surfaces of the two-part electronics bay."""
import FreeCAD as A
from frdm_stack import out
import views
from PIL import Image,ImageDraw,ImageFont

d=A.openDocument(str(out/'NoCarrier.FCStd'))
page=Image.new('RGB',(1520,896),'white')
draw=ImageDraw.Draw(page)


def label(x,y,text,size,bold=False,color='#17354c'):
    face='Arial Bold' if bold else 'Arial'
    font=ImageFont.truetype('/System/Library/Fonts/Supplemental/'+face+'.ttf',size)
    draw.text((x,y),text,font=font,fill=color)


def view(items,angle,x):
    views.items=[views.mesh(o.Shape,o.Tint) for o in items]
    im=views.render(angle,0,scale=8)
    im.thumbnail((710,500),Image.Resampling.LANCZOS)
    page.paste(im,(x+(710-im.width)//2,196+(500-im.height)//2))


label(50,34,'Direct chassis mounts',44,True)
label(51,95,'V2    /    Rev E fit study     •     Inside faces shown separately',24)
draw.line((50,144,1470,144),fill='#c1cdd5',width=2)
label(52,169,'Rear wall',28,True)
label(801,169,'Removable front cover',28,True)
rear={'Back','BackPosts','Adapters','AGM01','K64F','Radio','FlashSweep','LeadSpace','Switch'}
view([o for o in d.Objects if o.Name in rear],(1,-.24,.15),30)
view([o for o in d.Objects if o.Name not in rear],(-1,-.22,.22),780)
label(50,720,'Four 5 mm standoffs support the K64F.',23,True)
label(50,760,'The radio sits on molded lands beside the rocker.',22)
label(800,720,'Three 5 mm standoffs support the motor shield.',23,True)
label(800,760,'Teal blocks reserve space for terminal wiring.',22)
label(50,838,'Fit check only. Verify the screw beside the servo pins and the 1.09 mm adapter gap before fabrication.',23,True,'#9d4521')
page.save(out/'NoCarrier.png')
