"""Pololu S7V8F5 fixed, top view rotated 180 degrees from 0J1442.
X out, Y right, Z up. Component envelopes based on 0J4482."""
def build(b,shaft,union):
 y0,z0=34.785,116.245
 pcb=b(-16,y0,z0,1.02,11.43,16.51)
 holes=[(36.69+i*2.54,131.485) for i in range(4)]
 block=b(-14.98,35.42,130.215,2.54,10.16,2.54)
 parts=[]
 for i,(y,z) in enumerate(holes):
  drill=shaft(-17,y,z,.508,4)
  pcb=pcb.cut(drill)
  pin=b(-17.98,y-.32,z-.32,11.54,.64,.64)
  block=block.cut(pin)
  for x in [-16.035,-14.98]:
   pad=b(x,y-.85,z-.85,.035,1.7,1.7) if i==2 else shaft(x,y,z,.85,.035)
   parts.append((pad.cut(drill),'caab64'))
   if x>-16:block=block.cut(pad)
  parts.append((pin,'e6b764'))
 parts.extend([(pcb,'207648'),(block,'283442')])
 def part(y,z,w,h,d,col):parts.append((b(-14.98,y-w/2,z-h/2,d,w,h),col))
 part(40.5,127.62,4,4,1.8,'303442')
 part(40.5,123.22,3.2,3.2,.92,'242939')
 for y in [36.82,44.18]:
  for z in (128.8,127.15,125.5,123.95,122.3,120.65):
   part(y,z,1.95,1.15,.97,'b09773' if z>124 else '444550')
   for s in (-1,1):part(y+s*1.09,z,.23,1.15,.97,'bfcbcf')
 for y in (35.97,37.48,43.47,44.96):part(y,118.65,.78,1.45,.66,'55515b')
 for y in (39.5,41.5):part(y,119.89,1.15,.9,.05,'d7b471')
 for y in (35.97,37.48,38.99,40.5):part(y,116.99,.85,.9,.035,'cab27a')
 return parts
