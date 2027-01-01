from retain import *
from PIL import Image, ImageDraw,ImageFont
assert baseline
out=Path('../../baseline')
im=Image.new('RGB',(2290,1500),'white')
d=ImageDraw.Draw(im)
ink='#16344b';green='#067467'
def label(x,y,msg,n=30,c=ink,bold=False):
 f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',n)
 assert x+d.textlength(msg,font=f)<2285,msg
 d.text((x,y),msg,font=f,fill=c,anchor='lt')
def pic(groups,x,y,w,h,angle,scale):
 views.items=[views.mesh(a,c) for g in groups for a,c in data[g]]
 a=views.render(angle,0,scale)
 a.thumbnail((w,h),Image.Resampling.LANCZOS)
 im.paste(a,(x+(w-a.width)//2,y+(h-a.height)//2))
d.rectangle((0,0,2290,153),ink)
label(48,25,'SELF-BALANCING ROBOT     /     V2 MECHANICAL BASELINE',26,'#7fdcce',True)
label(46,67,'A1-E    /    Compact electronics chassis',54,'white',True)
label(50,203,'01    ASSEMBLED',30,green,True)
label(790,203,'02    SERVICE VIEW',30,green,True)
label(1650,203,'03    POWER COMPONENTS',30,green,True)
omit='BendAllowance PlugAllowance U1PlugSpace PCMReserve'.split()
closed=['Base','Crown','Hatch','CrownBolts','Spine','Door','Switch','Clamps','Controller','ControlNuts','RearNuts','KeeperNuts','FuseTies','CapTie','BuckTie']
pic(closed,15,275,730,1030,(1,-.60,.28),5.3)
omit+=' Base Crown Hatch CrownBolts Door Clamps PackBands PackLimit Wire3 Wire4 Wire5 Wire6 FuseLead'.split()
pic([g for g in data if g not in omit],753,285,818,1010,(1,0,0),11)
data['Mount']=[(back.common(b(-23,32,104,14,22,71)),'345776')]
pic(['Mount','Regulator','BuckBridge','BuckTie','FuseSleeve','FuseTies','Switch','FuseLead'],1620,260,625,510,(1,.53,.15),16)
label(1650,791,'Vertical fuse above the regulator',28,ink,True)
d.line((1645,849,2220,849),'#d3e1e5',3)
label(1650,907,'04    MIDDLE MODULE',30,green,True)
for i,(k,v) in enumerate([('Width','136 mm'),('Seam to seam',f'{150-rev.DROP} mm'),('Shell depth','53 mm'),('K64F / shield posts','4 / 3')]):
 label(1650,992+78*i,k,28)
 label(2050,992+78*i,v,29,ink,True)
label(48,1355,f'173.7 × 70 × {281-rev.DROP} mm overall',30,ink,True)
label(48,1411,'Width across wheels, depth and height',26)
label(785,1355,'Ethernet side gap reduced to 1.51 mm',30,ink,True)
label(785,1411,'USB opening unchanged • Routing guides hidden',26)
label(1650,1355,f'{rev.DROP} mm shorter overall',30,green,True)
label(1650,1411,'Nominal CAD dimensions • Fit pending',26)
im.save(out/'Overview.png')
views.items=[views.mesh(a,c) for g in data if g not in omit+['Mount'] for a,c in data[g]]
views.render((1,0,0),0,11).save(out/'OpenBay.png')
