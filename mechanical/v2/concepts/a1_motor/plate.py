from PIL import Image,ImageDraw,ImageFont
p=Image.new('RGB',(2080,1540),'white');d=ImageDraw.Draw(p)
ink='#182f44';teal='#08746c';slate='#43576b'
def text(x,y,msg,size=28,c=ink,strong=False,anchor='lt'):
 f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if strong else '')+'.ttf',size)
 d.text((x,y),msg,font=f,fill=c,anchor=anchor)
d.rectangle((0,0,2080,154),ink)
text(54,29,'A1-E     /     MOTOR SHIELD     •     FRONT COVER REMOVED',24,'#9de0d3',True)
text(52,69,'Both jumper pairs now face the controller',54,'white',True)
for i,title,sub,cap in [(0,'Previous orientation','Logic power exits toward the bucket.','Only 3 mm remains above the seam at the plug tail.'),(1,'Selected   /   180° rotation','Shield lowered 16.5 mm and shifted 1.5 mm left.','M1 and M2 exit on the right, in front of the radio.')]:
 x=520+1040*i
 text(x,201,title,37,teal if i else ink,True,'mt')
 a=Image.open('/tmp/orient%d.png'%i);a.thumbnail((855,982),Image.Resampling.LANCZOS)
 p.paste(a,(x-a.width//2,265))
 text(x,1285,sub,30,ink,True,'mt');text(x,1333,cap,28,slate,False,'mt')
d.line((1040,190,1040,1380),'#d1dde3',3)
d.rectangle((0,1410,2080,1540),'#ebf3f5')
for x,col,t in [(115,'#428fee','SCL0'),(385,'#14bf86','SDA0'),(674,'#ee4852','3.3 V logic'),(1035,'#ad78d2','Ground')]:
 d.rounded_rectangle((x,1461,x+58,1474),6,col);text(x+78,1453,t,28,ink,True)
text(1390,1443,'Wire colors identify proposed routes.',26,slate)
text(1390,1481,'Motor leads show exit clearance only.',26,slate)
p.save('Orientation.png');p.thumbnail((830,650));p.save('/tmp/compareMotor.png')
