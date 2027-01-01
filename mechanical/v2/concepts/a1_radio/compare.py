from PIL import Image,ImageDraw,ImageFont
p=Image.new('RGB',(1700,852),'white');d=ImageDraw.Draw(p)
def tag(x,y,t,n=30,col='#18374a'):
 d.text((x,y),t,col,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf',n),anchor='mt')
tag(850,32,'A1-E   /   HC-05 placement and motor lead clearance',43)
for i,f in enumerate(['Previous.png','Clearance.png']):
 a=Image.open(f)
 x=425+850*i
 a=a.crop((145,a.height-560,945,a.height))
 p.paste(a,(x-400,165))
 tag(x,110,['Before   /   Pins down','Revised   /   Pins up'][i],31,'#00796c')
 tag(x,755,['5.92 mm between PCB edges','16.92 mm between PCB edges'][i])
tag(850,809,'Gray plugs and arcs reserve space for jumper connections.',23,'#496575')
p.save('Placement.png');p.thumbnail((820,450));p.save('/tmp/placement-sm.png')
