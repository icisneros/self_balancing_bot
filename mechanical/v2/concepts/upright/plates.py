from PIL import Image,ImageDraw,ImageFont
ink='#192f45';teal='#08776e';slate='#455c72'
def start(title,k,h):
 global im,d
 im=Image.new('RGB',(2160,h),'white');d=ImageDraw.Draw(im)
 d.rectangle((0,0,2160,158),ink)
 label(56,26,'B2   /   REV 13      +      REV E ELECTRONICS                                      '+k,24,'#8ce4d3',True)
 label(52,64,title,63,'white',True)
def label(x,y,msg,n=29,c=ink,bold=False,anchor='lt'):
 font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',n)
 d.text((x,y),msg,c,font=font,anchor=anchor)
def view(i,name,x,y,scale,base=False):
 a=Image.open(f'/tmp/u{i}{name}.png')
 a=a.resize(tuple(round(t*scale) for t in a.size),Image.Resampling.LANCZOS)
 im.paste(a,(x-a.width//2,y-(a.height if base else a.height//2)))
def end(name):
 im.save(name+'.png');im.thumbnail((940,750));im.save('/tmp/'+name+'small.png')
titles=['Rev 13','A1   Compact','A2   Low controller','A3   Rotated shield']
heights=[235,281,303,305]
start('One mounting plane, three middle chassis layouts','EXTERIOR    /    SAME SCALE',1450)
for i in range(4):
 x=270+540*i
 label(x,214,titles[i],38,teal if i else slate,True,'mt')
 view(i,'closed',x,1172,.77,True)
 label(x,1214,f'{heights[i]} mm',42,ink,True,'mt')
 label(x,1281,'Original height' if i==0 else f'+{heights[i]-235} mm at the crown',29,slate,False,'mt')
d.rectangle((0,1360,2160,1450),'#e7f4f1')
label(1080,1390,'All four retain the 136 mm body width, 173.7 mm wheel span and the original bucket and crown shapes.',32,teal,True,'mt')
end('Exterior')
start('Behind the removable front cover','BOARD PLACEMENT    /    SAME SCALE',1520)
for i in (1,2,3):
 x=360+720*(i-1)
 label(x,205,titles[i],38,teal,True,'mt')
 view(i,'detail',x,1130,.755,True)
 label(x,1170,['','150 mm middle','172 mm middle','174 mm middle'][i],35,ink,True,'mt')
 for j,msg in enumerate([[],['Straight jumpers turn inward.','The shield sits near the motors.'],['Right-angle jumpers turn outward.','The shield sits near the battery.'],['The shield turns 90° to clear','a wider channel on its right.']][i]):
  label(x,1235+j*40,msg,30,slate,False,'mt')
d.rectangle((0,1370,2160,1520),'#e7f4f1')
label(1080,1400,'Orange   AGM01      /      Blue   Adafruit shield      /      Green   HC-05 and regulator      /      Red   Fuse and switch',30,teal,True,'mt')
label(1080,1460,'Gold curves show sample jumper bends. The complete harness and board fasteners are omitted.',28,slate,False,'mt')
end('Layouts')
for i in (1,2,3):
 start(titles[i],'FRONT SERVICE    /    CONCEPT',1260)
 for x,m in [(345,'ASSEMBLED'),(980,'COVER REMOVED'),(1720,'EXPLODED MIDDLE')]:label(x,211,m,28,teal,True,'mt')
 view(i,'closed',345,1105,.72,True)
 view(i,'front',980,1105,.67,True)
 view(i,'service',1720,693,.66)
 label(1080,1182,'Remove the four cover fasteners and pull the unwired panel forward. The electronics stay on the rear wall.',31,slate,False,'mt')
 end('A'+str(i))
