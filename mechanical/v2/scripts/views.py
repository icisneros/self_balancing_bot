"""Orthographic views from saved solids. Depth buffer adapted from V1 scripts/views.py."""
import FreeCAD as App, Part, MeshPart
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw,ImageFont
import sys
out=Path(__file__).resolve().parents[1]/'assembly'
def render(direction,mode):
    assert mode==0
    models=[(m,c) for _,_,m,c in items]
    view=np.array(direction,float)
    view/=np.linalg.norm(view)
    right=np.cross([0,0,1],view)
    right/=np.linalg.norm(right)
    axes=np.array([right,np.cross(right,view),view]).T
    parts=[m@axes for m,c in models]
    points=np.concatenate(parts).reshape(-1,3)
    origin=points.min(axis=0)
    scale=4.22
    w,h=np.ceil(np.ptp(points,axis=0)[:2]*scale).astype(int)+5
    depth=np.full((h,w),-np.inf)
    rgb=np.full((h,w,3),255,np.uint8)
    for part,(_,color) in zip(parts,models):
        tri=(part-origin)*scale+2
        normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        valid=normals[:,2]<-1e-7
        for (a,b,c),normal in zip(tri[valid],normals[valid]):
            x,y = np.ceil(np.minimum(np.minimum(a,b),c)[:2]).astype(int)
            X,Y = np.ceil(np.maximum(np.maximum(a,b),c)[:2]).astype(int)
            if X<=x or Y<=y:
                continue
            j,i = np.ogrid[y:Y,x:X]
            u,v = b-a,c-a
            s = ((i-a[0])*v[1]-(j-a[1])*v[0])/normal[2]
            t = ((j-a[1])*u[0]-(i-a[0])*u[1])/normal[2]
            z = a[2]+s*u[2]+t*v[2]
            region = depth[y:Y,x:X]
            mask = (s>=-1e-8)&(t>=-1e-8)&(s+t<=1.00000001)&(z>region)
            region[mask] = z[mask]
            light = normal @ [.35,.52,-.77]/np.linalg.norm(normal)
            rgb[y:Y,x:X][mask] = np.array(color)*(.53+.47*max(0,light))
    # Darken depth discontinuities to bring out terminals and panel edges.
    depth[depth==-np.inf]=-10000
    shade=np.ones_like(depth)
    for step,strength in [(2,.18),(6,.09),(14,.045)]:
        for axis in (0,1):
            for sign in (-1,1):
                gap=np.roll(depth,sign*step,axis)-depth
                shade-=strength*((gap>step*1.65)&(depth>-9999))
    return Image.fromarray((rgb*shade.clip(.52,1)[:,:,None]).astype(np.uint8))

def mesh(s,c):
    m=MeshPart.meshFromShape(Shape=s,LinearDeflection=.085,AngularDeflection=.25,Relative=False)
    pts,t=m.Topology
    return ('','',np.array([tuple(p) for p in pts])[t],list(bytes.fromhex(c)))
