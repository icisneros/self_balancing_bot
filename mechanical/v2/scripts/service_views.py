"""Rev 13 cropped mechanical views and exploded radio clamp."""
import views as v
from views import mesh
from rebuild import A,V,folder as dest,moved
from rebuild import box,Part
from PIL import Image, ImageDraw, ImageFont
d=A.openDocument(str(dest/'B2_Service.FCStd'))
def s(n):return d.getObject(n).Shape.copy()
im=Image.new('RGB',(2320,1720),'white')
draw=ImageDraw.Draw(im)
def label(x,y,t,size,c='#173349'):
    draw.text((x,y),t,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',size),fill=c,anchor='mm')
blue='98b1c7'
dark='354d63'
red='f26039'
teal='1ba795'
gold='df9f36'
def tile(i,ttl,caption,parts,dir,scale):
    x=580+1160*(i%2)
    y=425+860*(i//2)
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
def pieces(names,color,offset=0):
    return [(moved(s(n),x=offset),color) for n in names]
def crop(n,b):
    return (s(n).common(b),blue)
sw=pieces(['Rocker'],red)
keeper=pieces(['BezelKeeper'],teal)
kit=pieces(select(('BezelBolt','BezelNut','BezelWasher')),gold)
port=box(-19,54,72,31,16,54)
tile(0,'Rocker   /   Recessed keeper','Two M3 × 16 screws secure the outer frame.',[crop('Frame',port)]+sw+keeper+kit,(-.42,1,.32),3.8)
tile(1,'Service   /   Socket clears the switch','IMU and socket shown 6 mm forward on removal.',pieces(['IMU'],teal,6)+pieces(['IMUPlug'],dark,6)+sw+keeper+kit,(1,-.34,.32),3.1)
board=pieces(['Bluetooth'],'304967')+pieces(['RadioSocket'],'5e7787')
bridge=pieces(['RadioBridge'],teal)
tray=crop('RigidTray',box(-16,14,56,6,39,55))
radio=pieces(select(('RadioNut','RadioWasher','RadioBolt')),gold)
tile(2,'HC-05   /   Installed on carrier','Bridge grips the PCB edges below the antenna.',[tray]+board+bridge+radio,(1,-.36,.18),3.4)
tile(3,'HC-05   /   Exploded','Tray lands, radio, removable bridge and loose nuts.',[tray]+pieces(['Bluetooth'],dark,13)+pieces(['RadioBridge'],teal,31)+pieces(select('RadioNut'),gold,42)+pieces(select('RadioBolt'),gold,-13),(.55,-1,.44),3)
draw.line((80,860,2240,860),fill='#bed0da',width=3)
im.save(dest.parent/'documentation'/'Mounts.png')
# Drive retainer and battery straps, two tiles.
im=Image.new('RGB',(2320,880),'white')
draw=ImageDraw.Draw(im)
half=box(-30,-70,-20,60,140,75)
motors=pieces(['LeftMotor','RightMotor'],dark)
cap=pieces(['MotorRetainer'],teal)+pieces(select(('RetainerBolt','RetainerNut')),gold)
tub=[(s('MotorTub').cut(box(17.5,-70,-20,20,140,80)),blue)]
tile(0,'Motor retainer   /   Front wall cut away','One cap holds both motors. Four recessed M3 × 12 screws.',tub+motors+cap,(1,-.38,.62),2)
pack=pieces(['Battery'],'3388db')+pieces(select(('Tie','Overlap')),'ee843d')
tile(1,'Battery bay   /   Hatch and leads hidden','Two straps. Four stations. Nuts load from the sides.',pieces(['CrownFrame'],'83cbb9')+pack+pieces(['KitNut006','KitNut009','KitNut002','KitNut003'],gold),(1,-.42,.3),2)
im.save(dest.parent/'documentation'/'Retention.png')
