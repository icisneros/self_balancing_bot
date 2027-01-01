"""Illustrations from the same solid definitions as the carrier-free model."""
from service_bay import *
import views
import numpy as np
from PIL import Image, ImageFont, ImageDraw

ink='#152f43'
tealInk='#087577'
caution='#a45020'
paper='#ffffff'
grey='#405d70'
fontdir='/System/Library/Fonts/Supplemental/'
cache={}


def page(kicker,title):
    global img,d
    img=Image.new('RGB',(1600,1010),paper)
    d=ImageDraw.Draw(img)
    label(56,36,kicker,22,tealInk,True)
    label(54,72,title,47,ink,True)
    d.line((55,151,1545,151),fill='#c7d6dc',width=2)


def label(x,y,s,n=24,c=ink,b=False):
    font=ImageFont.truetype(fontdir+('Arial Bold' if b else 'Arial')+'.ttf',n)
    d.text((x,y),s,font=font,fill=c)


def project(keys,angle,area,scale=6,custom=None):
    items=[]
    for k in keys:
        if k not in cache:cache[k]=views.mesh(parts[k],colors[k])
        items.append(cache[k])
    for s,c in custom or []:items.append(views.mesh(s,c))
    views.items=items
    tile=views.render(angle,0,scale=scale)
    x,y,w,h=area
    tile.thumbnail((w,h),Image.Resampling.LANCZOS)
    img.paste(tile,(x+(w-tile.width)//2,y+(h-tile.height)//2))


def save(name):
    img.save(dst/(name+'.png'))


def keys(*names):
    return [k for k in parts if groups[k] in names]


def overview():
    page('01   /   CARRIER-FREE BAY                                     V2    •    FIT STUDY','The shield comes away with the front cover')
    label(54,177,'Rear wall',29,ink,True)
    label(835,177,'Inside of cover',29,ink,True)
    project(keys('Rear','RearWire','Flex'),(1,-.18,.13),(36,227,738,566))
    project(keys('Lid','LidWire'),(-1,-.16,.15),(820,227,740,566))
    label(55,813,'Fixed electronics',26,tealInk,True)
    label(55,858,'The upper fuse sits below the battery passage.',23)
    label(55,892,'The regulator is below the blue board, at left.',23)
    label(55,926,'The orange bridge holds the radio by its edges.',23)
    label(835,813,'Two posts and a printed lip',26,tealInk,True)
    label(835,858,'The lip holds the edge beside the servo pins.',23)
    label(835,892,'The two keyed plug positions are along the bottom.',23)
    label(835,926,'Colored lines show routes for wire bundles.',23)
    save('Layout')


def crop(names,region):
    pairs=[]
    for name in names:
        for solid in parts[name].Solids:
            if not region.BoundBox.intersect(solid.BoundBox):continue
            s=solid.common(region)
            if s.Volume>.0001:pairs.append((s,colors[name]))
    return pairs


def details():
    page('02   /   TOLERANCE CHECKS                                    NOMINAL CAD DIMENSIONS','Check these three fits before the first full print')
    trials=[
    ('Shield retainer',['Hook','Servo','Headers','ShieldPCB','Face'],box(9,-31,46,17,20,15),(-1,-.16,-.46),
     '0.58 mm to servo pins','The orange lip slips over the board edge.','Check that it seats without bending the PCB.'),
    ('Bluetooth keeper',['Radio','RadioKeeper','Back'],box(-22,28,68,14,27,42),(1,-.33,.5),
     '0.20 mm minimum gap','Check both sides for solder and board bow.','Keep the antenna end free of the clamp.'),
    ('Stack and shield',['ShieldPCB','Logic','Adapters','AGM01','Headers','K64F'],box(-2,-19,54,23,20,36),(.04,-1,.09),
     '1.09 mm to the adapters','Pink shows the right-angle plug allowance.','Fit the actual plugs and check wire bends.')]
    for i,(name,items,b,angle,metric,l1,l2) in enumerate(trials):
        x=52+506*i
        label(x,196,name,27,ink,True)
        project([],angle,(x,258,470,397),32,crop(items,b))
        label(x,694,metric,26,caution,True)
        label(x,752,l1,21)
        label(x,788,l2,21)
    d.line((55,880,1545,880),fill='#c7d6dc',width=2)
    label(55,915,'The lip replaces the screw that had only 0.03 mm of modeled clearance. The two remaining posts carry the shield.',24,grey)
    save('Clearances')


def motion():
    page('03   /   SERVICE ACCESS                                      WIRES SHOWN AS BUNDLE ENVELOPES','Open 32 mm, support the cover, then unplug')
    for i,dx in enumerate([0,32]):
        x=50+760*i
        label(x,187,'Closed' if not i else 'Service position',29,tealInk,True)
        groups1=['DriveAnchor','ControlAnchor','DrivePlug','ControlPlug','DriveTail','ControlTail','MotorOne','MotorTwo']
        pieces=[(shift(parts[k],dx if groups[k].startswith('Lid') else 0),colors[k]) for k in groups1]
        pieces+=[(loop(side,dx)[0],colors[key]) for side,key in [(-1,'DriveLoop'),(1,'ControlLoop')]]
        for k,t in [('Back',0),('Face',dx)]:
            cut=parts[k].common(box(-24,-54,39,52,108,21))
            pieces.append((shift(cut,t),colors[k]))
        project([],(-.66,-.025,.96),(x,253,705,372),10,pieces)
        label(x,658,'9.5 mm bend radius' if not i else '25.5 mm bend radius',26,caution,True)
        label(x,711,'Both loops sit above the motor tub.' if not i else 'Grip each plug by its housing.',24)
        label(x,750,'Check for pinching at the lower corners.' if not i else 'Release both latches before lifting the cover free.',23)
    d.rounded_rectangle((48,843,1540,964),radius=12,fill='#eaf3f4')
    label(76,864,'Each flexible span holds 86.85 mm of centerline length in the model.',25,ink,True)
    label(76,909,'Confirm cable flexibility, latch access and loose-wire behavior with a mock-up. No live disconnection.',23,grey)
    save('CoverTravel')


def power():
    page('04   /   POWER AND RETENTION                                 FIXED TO THE REAR WALL','Keep power hardware clear of the moving cover')
    for x,names,b,angle,title,metric,t1,t2 in [
        (55,['Fuse','Sleeve','Back','BatteryPos','Fused','BatteryNeg','K64F','BusFixed','UART'],
         box(-20,10,120,34,42,23),(1,-.26,.36),'F1   /   Fuse at the crown inlet','Check the sleeve and saddle fit',
         'The insulated fuse rests between two printed clips.','Keep the unfused lead short and away from the strap slots.'),
        (830,['Back','Regulator','RegBand','RegIn','SolderPair','Peripherals','EncoderPower','K64F'],
         box(-24,-53,43,21,39,38),(1,-.45,.36),'U1   /   5 V regulator','Check band pressure and temperature',
         'The band holds the module on two insulating lands.','Keep the strap off tall parts and insulate all solder joints.')]:
        label(x,196,title,27,ink,True)
        project([],angle,(x,265,677,409),24,crop(names,b))
        label(x,729,metric,25,caution,True)
        label(x,787,t1,22)
        label(x,822,t2,22)
    label(55,925,'The battery, switch and 3 A fuse selection still require powered qualification.',23,grey)
    save('Power')


if __name__=='__main__':
    for action in (details,motion,power,overview):
        action()
        print(action.__name__,flush=True)
