from PIL import Image, ImageDraw, ImageFont
ink='#142f45';teal='#007972';slate='#414f64'
def lab(x,y,t,size=30,c=ink,strong=False,center=False):
 f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if strong else '')+'.ttf',size)
 a='mt' if center else 'lt'
 left,_,right,_=d.textbbox((x,y),t,font=f,anchor=a)
 assert left>=0 and right<=2160,t
 d.text((x,y),t,c,f,anchor=a)
def init(title,h):
 global im,d
 im=Image.new('RGB',(2160,h),'white');d=ImageDraw.Draw(im)
 d.rectangle((0,0,2160,160),ink)
 lab(55,26,'V2    /    A1 REVISIONS                                          ELECTRONICS BAY     •     DIMENSIONS IN MM',25,'#a0dfd4',True)
 lab(52,68,title,61,'white',True)
def pic(n,k,x,y,w,h):
 a=Image.open('/tmp/A1-'+n+k+'.png')
 a.thumbnail((w,h),Image.Resampling.LANCZOS)
 im.paste(a,(x-a.width//2,y-a.height//2))
def save(k):
 im.save(k+'.png');im.thumbnail((880,780));im.save('/tmp/'+k+'s.png')
init('How close can J26 get to the side wall?',1840)
d.line((1080,210,1080,1680),'#c4d4d9',3)
for n,x,title,sub in [('E',540,'A1-E    /    Ethernet retained','9.5 mm farther left     •     14 mm USB recess'),('N',1620,'A1-N    /    Ethernet removed','19.5 mm farther left     •     4 mm USB recess')]:
 lab(x,213,title,44,ink,True,True);lab(x,282,sub,32,teal,True,True)
 pic(n,'front',x,819,905,950)
 lab(x,1325,'J26   /   Section through the left wall',31,ink,True,True)
 pic(n,'section',x,1531,828,298)
d.rectangle((0,1710,2160,1840),'#e5f3f1')
lab(1080,1733,'The teal plug enters from the left. Both assemblies keep the same 150 mm middle height and 136 mm shell width.',31,ink,True,True)
lab(1080,1790,'The red wire shows the fuse-to-switch route. Gold curves show sample jumper bends. Remaining wiring is omitted.',28,slate,False,True)
save('Comparison')
for n,name in [('E','Ethernet retained'),('N','Ethernet removed')]:
 init('A1-'+n+'    /    '+name,1300)
 for x,t in [(365,'ASSEMBLED    /    SWITCH SIDE'),(1090,'FRONT ACCESS'),(1800,'EXPLODED    /    USB SIDE')]:lab(x,225,t,26,teal,True,True)
 pic('E','closed',365,700,674,843)
 pic(n,'front',1090,700,655,843)
 pic(n,'service',1800,700,683,843)
 lab(1080,1175,'The rocker moves up 46 mm. The regulator sits vertically below it. Both AGM01 rows point inward.',33,ink,True,True)
 lab(1080,1235,'The four-screw cover carries no electronics. The two revisions share the same exterior on the switch side.',29,slate,False,True)
 save('A1-'+n)
