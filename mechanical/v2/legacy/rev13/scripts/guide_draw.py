"""Drawing tools for guide.py: ray traced pictures, page furniture and part thumbnails."""
from guide_steps import *
import Part
import hashlib, subprocess, sys, tempfile, zlib
import numpy as np
from PIL import Image, ImageFilter
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle, RegularPolygon

STUDIO,PDF = sys.argv[1],Path(sys.argv[2])
CACHE = Path(sys.argv[3] if len(sys.argv)>3 else tempfile.mkdtemp()); CACHE.mkdir(parents=True,exist_ok=True)
have = {f.name for f in fm.fontManager.ttflist}
plt.rcParams.update({'font.family':'Arial' if 'Arial' in have else 'DejaVu Sans','pdf.fonttype':42})
INK,SKY,CARD,HOT = '#1c2b38','#dcebf5','#ffffff','#e2231a'
PAGE = (11.,8.5)
DPI = 180

# ---- colors. Bright enough for the ink outlines to read.
STEEL,DARK,ZINC,BRASS = '59626b','39434c','a9b3bb','d3a545'
TINT = dict(MotorTub='5f86a8',EndPlate='8fb4d0',EndPlate001='8fb4d0',Frame='cfd8df',SeatedCover='35a08f',FlushField='35a08f',
    CrownFrame='35a08f',BatteryFace='5f86a8',RigidTray='f7c843',BezelKeeper='ff8526',RadioBridge='ff8526',MotorRetainer='ff8526',
    RedBoard='d2403c',MotorShield='2f7fc1',Bluetooth='2c8f63',IMU='8256b0',Battery='3f74d1',LeftMotor='9aa5ae',RightMotor='9aa5ae',
    LeftHub='e0b04a',RightHub='e0b04a',LeftWheel='3a434c',RightWheel='3a434c')
def tint(name):
    if name in TINT: return TINT[name]
    k = kind(name) or ''
    if name.startswith(('Tie','Overlap')): return '6b4fa0'
    if 'Stud' in name or k=='Standoff': return BRASS
    if k=='IMU ring': return 'f3f3ea'
    if k=='4-40x3/8': return ZINC
    if 'nut' in k: return '8d979f'
    if 'washer' in k: return 'c3cbd1'
    return STEEL
def solids(name):
    """Split boards and the switch so chips and headers read against the circuit board."""
    s = PARTS[name]
    if name in ('RedBoard','MotorShield','Bluetooth','IMU'):
        out = [(s.Solids[0],TINT[name])]
        for q in s.Solids[1:]:
            b = q.BoundBox; pin = min(b.YLength,b.ZLength)<.8
            out.append((q,'d9dee2' if pin or q.Volume<3 else DARK))
        if name=='MotorShield': out = [(q,'3da35d' if q.Volume>500 and q.BoundBox.XMax>14 else c) for q,c in out]
        if name=='Bluetooth': out[1] = (out[1][0],'4bb585')
        return out
    if name=='Rocker': return [(q,'e2382f' if q.BoundBox.YMax>65.1 and q.Volume>10 else 'd9dee2' if q.BoundBox.YMax<51.2 or q.Volume<1 else DARK) for q in s.Solids]
    return [(s,tint(name))]

rgb = lambda h:(np.array([int(h[i:i+2],16) for i in (0,2,4)])/255)**2.2
MESH = {}
def facets(s):
    """Triangles, and a plane number per triangle. Zero on curved faces."""
    b = s.BoundBox
    # Round parts need a fine mesh for clean outlines. Large parts and chip detail do not.
    size = sorted((b.XLength,b.YLength,b.ZLength))[1]
    tol = .15 if len(s.Faces)>400 or size<1 else max(.015,min(.06,size*.004))
    s = s.copy(); s.tessellate(tol)
    tri,plane = [],[]
    for f in s.Faces:
        vs,fs = f.tessellate(tol)
        if not fs: continue
        t = np.array([tuple(v) for v in vs])[fs,:]
        k = 0
        if isinstance(f.Surface,Part.Plane):
            a = f.Surface.Axis; k = round(abs(f.Surface.Position.dot(a)),1)*(1 if abs(a.z)>.9 else 1.7 if abs(a.x)>.9 else 2.3)+.3
        tri.append(t); plane.append(np.full(len(t),k))
    return np.vstack(tri).astype(float),np.concatenate(plane)
def mesh(name,clip=None):
    key = (name,clip)
    if key not in MESH:
        out = []
        for s,c in solids(name):
            if clip: s = s.cut(Part.makeBox(clip[3],clip[4],clip[5],V(*clip[:3])))
            if s.Faces: out.append((*facets(s),c))
        MESH[key] = out
    return MESH[key]

def shot(items,eye,wh,pad=1.05,extra=(),focus=None):
    """items: (name, offset, clip). extra: names added to MESH by the caller. Returns picture and projection.

    focus: (point, width in mm) frames a detail instead of the whole scene.
    """
    lit,normals,ids = [],[],[]
    todo = [(m,np.array(move or (0,0,0),float),name) for name,move,clip in items for m in mesh(name,clip)]
    todo += [(m,np.zeros(3),n) for n in extra for m in MESH[(n,None)]]
    for i,((t,plane,c),move,name) in enumerate(todo):
        p = t+move
        n = np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]); n /= np.maximum(np.linalg.norm(n,axis=1),1e-12)[:,None]
        flat = p.reshape(-1,9)
        same = np.tile([.15+.8*((i*37)%11)/11,.15+.8*((i*53)%7)/7,.15+.8*((i*29)%13)/13],(len(p),1))
        same[:,0] = (same[:,0]+.37*plane)%.8+.15
        lit.append(np.c_[flat,np.tile(rgb(c),(len(p),1))]); normals.append(np.c_[flat,.55+.4*n]); ids.append(np.c_[flat,same])
    lit,normals,ids = map(np.vstack,(lit,normals,ids))
    e = np.array(eye,float); e /= np.linalg.norm(e)
    r = np.cross([0,0,1],e); r /= np.linalg.norm(r); v = np.cross(e,r)
    # Center the scene, so the renderer's ray plane at 300 stays in front of it.
    pts = lit[:,:9].reshape(-1,3); mid = (pts.min(0)+pts.max(0))/2; mid[2] = pts[:,2].min()
    for d in (lit,normals,ids): d[:,:9] -= np.tile(mid,3)
    pts = pts-mid
    w,h = 2*wh[0],2*wh[1]
    px,py = pts@r,pts@v
    scale = max((px.max()-px.min())/w,(py.max()-py.min())/h)*pad*2
    cx,cy = (px.max()+px.min())/2,(py.max()+py.min())/2
    if focus:
        q = np.array(focus[0],float)-mid; cx,cy,scale = q@r,q@v,focus[1]/wh[0]
    def trace(data,q):
        raw,args = data.astype('float32').tobytes(),[str(x) for x in (STUDIO,w,h,q,*eye,1,cx,cy,scale/2)]
        saved = CACHE/hashlib.sha1(raw+repr(args[1:]).encode()).hexdigest()
        if not saved.exists(): saved.write_bytes(zlib.compress(subprocess.check_output(args,input=raw),1))
        return np.frombuffer(zlib.decompress(saved.read_bytes()),'uint8').reshape(h,w,3)
    clean = lambda a:np.asarray(Image.fromarray(a).filter(ImageFilter.MedianFilter(3))).astype(int)
    color,nn,ii = trace(lit,5),clean(trace(normals,0)),clean(trace(ids,0))
    solid = ii.sum(2)>0
    edge = np.zeros((h,w),bool)
    for m,limit in ((nn,42),(ii,8)):
        for ax in (0,1):
            hit = np.abs(np.diff(m,axis=ax)).max(2)>limit
            if ax==0: edge[1:] |= hit; edge[:-1] |= hit
            else: edge[:,1:] |= hit; edge[:,:-1] |= hit
    out = np.dstack([np.where(edge[...,None],[28,43,56],color),255*(solid|edge)]).astype('uint8')
    im = Image.fromarray(out,'RGBA').resize(wh,Image.Resampling.LANCZOS)
    def project(q):
        q = np.array(q,float)-mid
        return wh[0]/2+(q@r-cx)/scale, wh[1]/2-(q@v-cy)/scale
    return im,project

# ---- page furniture
def page(number):
    fig = plt.figure(figsize=PAGE,facecolor=SKY)
    fig.text(.965,.03,str(number),ha='right',fontsize=15,weight='bold',color=INK)
    return fig
def card(fig,x,y,w,h,fc=CARD,lw=1.6,r=.012,z=0):
    ax = fig.add_axes([0,0,1,1],zorder=z); ax.set(xlim=(0,PAGE[0]),ylim=(0,PAGE[1])); ax.axis('off')
    ax.add_patch(FancyBboxPatch((x*11,y*8.5),w*11,h*8.5,boxstyle=f'round,pad=0,rounding_size={r*11}',fc=fc,ec=INK,lw=lw))
ARROW = dict(arrowstyle='simple,head_width=1.15,head_length=.9,tail_width=.42',fc=HOT,ec='white',lw=1.1,shrinkA=0,shrinkB=0)
def picture(fig,rect,im,arrows=(),z=2,head=10):
    ax = fig.add_axes(rect,zorder=z); ax.imshow(np.asarray(im),interpolation='lanczos'); ax.axis('off'); ax.patch.set_alpha(0)
    ax.set_xlim(0,im.width); ax.set_ylim(im.height,0)
    for a,b in arrows: ax.annotate('',xy=b,xytext=a,arrowprops=dict(ARROW,mutation_scale=head),annotation_clip=False)
    return ax

LABEL = {'M3x8':'M3 × 8','M3x12':'M3 × 12','M3x16':'M3 × 16','M2.5x6':'M2.5 × 6','4-40x3/8':'4-40 × 3/8"','Set screw':'4-40 set',
    'Standoff':'M2.5 standoff','MotorTub':'01 Tub','Motor plate':'02 + 03 Plates','Frame':'04 Frame','SeatedCover':'05 Cover','RigidTray':'06 Tray',
    'BezelKeeper':'07 Keeper','RadioBridge':'08 Bridge','CrownFrame':'09 Crown','BatteryFace':'10 Hatch','MotorRetainer':'11 Retainer',
    'Rocker':'Switch','MotorShield':'Motor shield','Bluetooth':'HC-05'}
FRONT = (1,.62,.55)
# Thumbnail source part, eye and relative size.
SHOW = {'Motor plate':('EndPlate001',(.55,1,.4),.75),'Gearmotor':('LeftMotor',(1,.8,.5),1),'Hub':('LeftHub',(.6,-1,.5),.5),
    'Wheel':('LeftWheel',(.5,1,.35),1),'Strap':('Tie001',(1,.7,.5),.8),'Standoff':('ArduinoPost',(.5,1,.6),.5),'IMU ring':('InsulatingRing',(1,.6,.5),.3),
    'M3x8':('LeftMotorHigh',(.8,.5,.5),.42),'M3x12':('KitBolt004',(.6,1,.5),.52),'M3x16':('KitBolt',(.6,1,.5),.62),'M3 nut':('KitNut004',(1,.7,.5),.36),
    'M3 washer':('Washer005',(1,.7,.5),.4),'M2.5x6':('ArduinoRearScrew',(-.6,1,.5),.4),'M2.5 nut':('ArduinoNut',(1,.7,.5),.3),
    '4-40x3/8':('LeftWheelScrew',(1,.7,.5),.46),'Set screw':('LeftSetScrew',(1,.6,.5),.26),'BezelKeeper':('BezelKeeper',(.6,1,.4),.75),
    'Rocker':('Rocker',(.7,1,.45),.7),'RadioBridge':('RadioBridge',FRONT,.7),'IMU':('IMU',(1,.45,.35),.6),'Bluetooth':('Bluetooth',(1,.45,.35),.85)}
SMALL = {k:v[2] for k,v in SHOW.items()}
THUMB = {}
def thumb(k,wh=(420,390)):
    if k not in THUMB:
        name,eye,_ = SHOW.get(k,(k,FRONT if k not in('RedBoard','MotorShield') else (1,.35,.4),1))
        names = pick(name) if k in ('M3x8',) else [name]
        if k=='Standoff': names = ['ArduinoPost','ArduinoStud']
        if k=='Strap': names = ['Tie001','Overlap001']
        if k=='SeatedCover': names = ['SeatedCover','FlushField']
        THUMB[k] = shot([(n,None,None) for n in names],eye,wh,1.04)[0]
    return THUMB[k]
def needs_box(fig,x,y,counts):
    """LEGO-style 'you need' box. x, y is its top left corner."""
    cell,h = min(.0725,.354/len(counts)),.15
    card(fig,x,y-h,cell*len(counts)+.008,h,fc='#fff6cf',lw=1.3,r=.008)
    for i,(k,q) in enumerate(counts.items()):
        px,s = x+.004+cell*i,SMALL.get(k,1)
        w_,h_ = .064*s*cell/.0725,.085*s
        picture(fig,[px+(cell-w_)/2,y-.05-h_/2,w_,h_],thumb(k),z=4)
        fig.text(px+cell/2,y-h+.031,f'{q}×',fontsize=13,weight='bold',ha='center',color=INK,zorder=6)
        fig.text(px+cell/2,y-h+.012,LABEL.get(k,k),fontsize=7.8,ha='center',color=INK,zorder=6)

def state(n):
    """Parts already in this step's assembly, and its stages with names resolved."""
    before,stages = None,[]
    for m,i,names,move,fixed in walk():
        if m==n:
            if before is None: before = fixed
            stages.append((names,move))
    return before,stages
def view(fig,rect,n,eye,arrows=(),clips=None,only=None,seat=(),hide=(),base=True,scale=1,extra=(),pad=1.05,focus=None,head=10):
    """Draw step n. arrows: (stage, part prefix, length, optional test for the visible side). seat: stages drawn in place. only: stages drawn."""
    before,stages = state(n)
    clips = clips or {}
    show = (lambda p:True) if base is True else (lambda p:p in base) if base else (lambda p:False)
    items = [(p,None,clips.get(p)) for p in before if show(p) and not p.startswith(tuple(hide) or ('\0',))]
    for i,(names,move) in enumerate(stages):
        if only is not None and i not in only: continue
        off = None if i in seat or move is None else tuple(np.array(move)*scale)
        items += [(p,off,clips.get(p)) for p in names]
    x,y,w,h = rect
    im,p = shot(items,eye,(int(w*11*DPI),int(h*8.5*DPI)),pad,extra,focus)
    if focus: card(fig,x,y,w,h,r=.001,lw=1.3,z=3)
    lines = []
    for i,prefix,length,*side in arrows:
        names,move = stages[i]
        move = np.array(move,float)*scale; u = move/np.linalg.norm(move)
        for q in names:
            if not q.startswith(prefix): continue
            b = PARTS[q].BoundBox; c = np.array(tuple(b.Center))
            if side and not side[0](b.Center): continue
            lead = abs(u@np.array([b.XLength,b.YLength,b.ZLength]))/2
            start = c+move-u*(lead+1); lines.append((p(start),p(start-u*length)))
    return picture(fig,rect,im,lines,z=4 if focus else 2,head=head),p

def step(fig,n,col,caption):
    x = .03+.48*col
    card(fig,x,.075,.46,.875)
    fig.text(x+.016,.875,str(n),fontsize=44 if n<10 else 36,weight='bold',color=INK,zorder=6)
    if needs(n): needs_box(fig,x+(.081 if n<10 else .09),.935,needs(n))
    fig.text(x+.23,.125,caption,fontsize=14,weight='bold',ha='center',va='center',color=INK,zorder=6,linespacing=1.25)
    return x
note = lambda fig,x,y,t:fig.text(x,y,t,fontsize=10.5,color=INK,zorder=6,ha='center')

