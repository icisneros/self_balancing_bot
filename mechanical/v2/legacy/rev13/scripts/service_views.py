"""Rev 13 motor retainer and battery strap views."""
import views as v
from views import mesh
from rebuild import A,box,folder as dest
from PIL import Image, ImageDraw, ImageFont
d=A.openDocument(str(dest/'B2_Service.FCStd'))
def s(n):return d.getObject(n).Shape.copy()
im=Image.new('RGB',(2320,880),'white')
draw=ImageDraw.Draw(im)
def label(x,y,t,size,c='#173349'):
    draw.text((x,y),t,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',size),fill=c,anchor='mm')
blue='98b1c7'
dark='354d63'
teal='1ba795'
gold='df9f36'
def tile(i,ttl,caption,parts,dir,scale):
    x=580+1160*i
    y=425
    v.items=[]
    for obj,c in parts:
        n,g,m,t=mesh(obj,c)
        v.items.append((n,g,m*scale,t))
    pic=v.render(dir,0)
    pic.thumbnail((1080,625),Image.Resampling.LANCZOS)
    im.paste(pic,(x-pic.width//2,y-pic.height//2))
    label(x,y-362,ttl,44)
    label(x,y+365,caption,31,'#335e77')
def select(prefix):
    return [o.Name for o in d.Objects if hasattr(o,'Tint') and o.Name.startswith(prefix)]
def pieces(names,color):
    return [(s(n),color) for n in names]
motors=pieces(['LeftMotor','RightMotor'],dark)
cap=pieces(['MotorRetainer'],teal)+pieces(select(('RetainerBolt','RetainerNut')),gold)
tub=[(s('MotorTub').cut(box(17.5,-70,-20,20,140,80)),blue)]
tile(0,'Motor retainer   /   Front wall cut away','One cap holds both motors. Four recessed M3 × 12 screws.',tub+motors+cap,(1,-.38,.62),2)
pack=pieces(['Battery'],'3388db')+pieces(select(('Tie','Overlap')),'ee843d')
tile(1,'Battery bay   /   Hatch and leads hidden','Two straps. Four stations. Nuts load from the sides.',pieces(['CrownFrame'],'83cbb9')+pack+pieces(['KitNut006','KitNut009','KitNut002','KitNut003'],gold),(1,-.42,.3),2)
im.save(dest.parent/'documentation'/'Retention.png')
