from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(2200,1570),'white');d=ImageDraw.Draw(im)
ink='#173147';teal='#087771';gray='#425973'
def lab(x,y,msg,n=32,c=ink,bold=False):
 f=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',n)
 assert x+d.textlength(msg,font=f)<2195,msg
 d.text((x,y),msg,font=f,fill=c,anchor='lt')
def pic(k,x,y,w,h):
 a=Image.open('/tmp/m3'+k+'.png');a.thumbnail((w,h),Image.Resampling.LANCZOS)
 im.paste(a,(x+(w-a.width)//2,y+(h-a.height)//2))
d.rectangle((0,0,2200,155),ink)
lab(58,27,'A1-E   /   THREE-POST FIT STUDY                                     ADAFRUIT MOTOR SHIELD   v2.3',26,'#87d9ce',True)
lab(55,66,'Three mounting holes, no retaining lip',60,'white',True)
lab(55,200,'01    INSTALLED ORIENTATION',29,teal,True)
lab(1125,200,'02    EXPLODED HARDWARE',29,teal,True)
pic('tilt',35,270,1000,765);pic('exp',1105,270,1025,765)
lab(65,1050,'The board stays rotated 180° with VM at the top.',31,gray)
lab(1125,1050,'The rear wall is hidden to show all three posts.',31,gray)
d.line((50,1128,2140,1128),'#cbdde1',3)
a=Image.open('/tmp/m3face.png').crop((736,770,1042,924)).resize((642,324),Image.Resampling.LANCZOS)
im.paste(a,(64,1184))
lab(776,1188,'03    SERVO-SIDE SCREW',29,teal,True)
lab(776,1250,'0.13 mm nominal gap to the servo base',45,ink,True)
lab(776,1335,'A 3.8 mm head clears the modeled plastic. A 4.5 mm head overlaps it.',32,gray)
lab(776,1393,'On the back, face a standoff flat toward the servo solder joints.',32,gray)
lab(776,1451,'Test this corner on the physical board before drilling the wall.',32,teal,True)
im.save('Mounts.png');im.thumbnail((900,680));im.save('/tmp/preview3.png')
