from build import *
import numpy as np
from PIL import Image,ImageDraw,ImageFont
def mesh(seq):return [views.mesh(a,c) for a,c in seq]
new={g:mesh(seq) for g,seq in installed.items()}
def shot(key,items,angle,s):
 views.items=items
 pic=views.render(angle,0,s)
 pic.save('/tmp/m3'+key+'.png')
 return pic
flat=sum(new.values(),[])
face=shot('face',flat,(1,0,0),16)
tilt=shot('tilt',flat,(1,-.56,.52),15)
exp=[]
for g,lst in new.items():
 dx={'Standoffs':-12,'RearNuts':-25,'Screws':21}.get(g,0)
 for _,_,m,c in lst:exp.append(('','',m+[dx,0,0],c))
ex=shot('exp',exp,(.85,-1,.45),13)
inside=flat+sum([mesh(seq) for g,seq in stay.items() if g not in ('Door','Clamps','Crown','Base','PlugAllowance','BendAllowance')],[])
ch=shot('ch',inside,(1,0,0),7)
ch.save('Installed.png')
print('rendered',flush=True)
