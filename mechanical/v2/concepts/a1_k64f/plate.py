from retain import *
from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(2060,1480),'white')
d=ImageDraw.Draw(im)
ink='#142e44';green='#087467'
def label(x,y,msg,n=30,c=ink,bold=False):
 f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',n)
 assert x+d.textlength(msg,font=f)<2058,msg
 d.text((x,y),msg,font=f,fill=c,anchor='lt')
def pic(groups,x,y,w,h,angle,scale,offset={}):
 views.items=[views.mesh(shift(a,x=offset.get(g,0)),c) for g in groups for a,c in data[g]]
 a=views.render(angle,0,scale)
 a.thumbnail((w,h),Image.Resampling.LANCZOS)
 im.paste(a,(x+(w-a.width)//2,y+(h-a.height)//2))
im=Image.new('RGB',(2100,1500),'white')
d=ImageDraw.Draw(im)
d.rectangle((0,0,2100,144),ink)
label(48,24,'A1-E    /    NXP 28163 REV E     •     ALL DIMENSIONS IN mm',25,'#7fdcce',True)
label(46,67,'FRDM-K64F    /    Four-post mounting pattern',52,'white',True)
label(50,195,'01    COMPONENT SIDE',30,green,True)
label(1110,195,'02    INSTALLED WITH THE AGM01',30,green,True)
pic(['Controller','ControlScrews','ControlScrewsWashers'],36,270,980,616,(1,0,0),20)
data['Bay']=[(back.common(b(-23,-69,113,36,101,59)),'345776')]
pic(['Controller','ControlScrews','ControlScrewsWashers','ControlPosts','AGM01','Bay','Elbows'],1060,250,1000,660,(1,-.74,.42),14)
label(54,909,'Fit all four screws before plugging in the AGM01.',31)
label(1100,909,'J26 faces the side opening. Ethernet stays fitted.',31)
d.line((50,998,2040,998),'#c5d4dd',3)
label(50,1044,'03    CHASSIS DRILL CENTERS',29,green,True)
label(1105,1044,'04    REVISED SPINE',29,green,True)
label(56,1108,'Viewed from the front, with USB on the left',29)
for i,(y,z) in enumerate(k64.mounts):
 x=66+490*(i%2);h=1190+115*(i//2)
 d.ellipse((x,h,x+38,h+38),fill=green)
 d.ellipse((x+10,h+10,x+28,h+28),fill='white')
 label(x+63,h+3,f'Y {y:+.3f}    Z {z:.3f}',29,ink,True)
label(57,1412,'The upper USB-side hole is 1.219 mm farther left.',30,green,True)
pic(['ControlPosts','Bay'],1080,1092,565,370,(1,-.34,.33),10)
for j,msg in enumerate(['Ø3.175 PCB holes','Ø2.90 wall holes','5 mm standoffs','M2.5 × 5 screws']):
 label(1690,1140+73*j,msg,28,ink,j==0)
im.save('K64F.png')
im.thumbnail((930,700));im.save('/tmp/kreve/preview.png')
