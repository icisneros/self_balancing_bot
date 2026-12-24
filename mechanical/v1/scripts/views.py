"""Render orthographic and exploded previews from the saved FreeCAD meshes."""
from build import App, FILE, pieces
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from matplotlib.font_manager import findfont

import sys
drive = '--drive' in sys.argv
assembly = '--assembly' in sys.argv or drive
if assembly:
    from chassis import FILE
    import MeshPart
if drive:
    from drivetrain import OUTPUT as FILE
doc = App.openDocument(str(FILE))
doc.recompute()
colors = [(63,93,122), (50,152,155), (106,146,182), (234,144,58), (234,144,58)]
offsets = [(0,0,0),(0,0,35),(0,0,70),(0,40,0),(0,-40,0)]
models = []
if drive:
    objects = [doc.Frame.LinkedObject.Document.getObject(n) for n,_,_ in pieces]
    objects += list(doc.LeftDrive.Group) + list(doc.RightDrive.Group)
    colors += [(174,184,194),(222,176,89),(45,52,62)]*2
else:
    objects = [doc.getObject(n) for n,_,_ in pieces]
for obj in objects:
    mesh = (MeshPart.meshFromShape(Shape=obj.Shape, LinearDeflection=0.015,
                                   AngularDeflection=0.15, Relative=False)
            if assembly else obj.Mesh)
    vertices, faces = mesh.Topology
    models.append(np.array([tuple(v) for v in vertices])[faces])

def render(direction, exploded=False):
    # Orthographic software depth buffer, independent of display and GPU.
    view = np.array(direction, float)
    view /= np.linalg.norm(view)
    right = np.cross([0,0,1],view)
    right /= np.linalg.norm(right)
    axes = np.array([right,np.cross(right,view),view]).T
    parts = [(m + (d if exploded else 0)) @ axes for m,d in zip(models,offsets)]
    points = np.concatenate(parts).reshape(-1,3)
    origin = points.min(axis=0)
    scale = min(1380 / np.ptp(points[:,1]), 1700 / np.ptp(points[:,0])) if drive else 1380 / np.ptp(points[:,1])
    w,h = np.ceil(np.ptp(points, axis=0)[:2]*scale).astype(int)+4
    depth = np.full((h,w),-np.inf)
    rgb = np.full((h,w,3),255,np.uint8)
    for model, part, color in zip(models,parts,colors):
        tri = (part-origin)*scale+2
        normals = np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        # Shade the interior walls so the openings remain visible head-on.
        centers = model.mean(axis=1)
        inward = (centers[:,:2]*(normals @ axes.T)[:,:2]).sum(axis=1) > 1e-6 * np.linalg.norm(normals, axis=1)
        for (a,b,c), normal, inside in zip(tri,normals,inward):
            if normal[2] >= -1e-8:
                continue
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
            rgb[y:Y,x:X][mask] = np.array(color)*(.49+.61*max(0,light))*(.42 if inside else 1)
    return Image.fromarray(rgb)

sheet = Image.new("RGB",(2200,1120),"white")
draw = ImageDraw.Draw(sheet)
def label(x,y,txt,size=30,anchor="mm"):
    draw.text((x,y),txt,fill="#17344d",font=ImageFont.truetype(findfont("DejaVu Sans"),size),anchor=anchor)
label(62,61,"V1   /   Chassis and drivetrain" if drive else "V1   /   Parametric chassis" if assembly else "V1   /   Chassis reference",47,"lm")
label(2138,61,("FreeCAD solids" if assembly else "STL geometry")+"   •   dimensions in mm",28,"rm")
views = [(325,"Front (+X)",(1,0,0),False),(755,"USB (−Y)",(0,-1,0),False),
                            (1025,"Switch (+Y)",(0,1,0),False),(1680,"Exploded",(1,-.76,.6),True)]
if assembly:
    offsets = [(0,0,0),(0,0,35),(0,0,70),(0,35,0),(0,-35,0)]
    views = [(355,"USB side",(1,-.9,.42),False),(1050,"Switch side",(1,.9,.42),False),
             (1810,"Exploded",(1,-.78,.85),True)]
if drive:
    offsets = [(0,0,0)]*11
    views = [(333,"Front",(1,0,0),False),(960,"USB side",(1,-1.4,.35),False),
             (1740,"Axle detail • enclosure hidden",(1,-.3,.45),False)]
for x,title,view,explode in views:
    if drive and x==1740:
        models,colors=models[3:],colors[3:]
    im = render(view,explode)
    im.thumbnail((870 if drive else 940,795),Image.Resampling.LANCZOS)
    sheet.paste(im,(x-im.width//2,147))
    label(x,994,title)
label(1100,1070,"159.7 wheel track    /    167.7 across tires    /    221.5 standing height     •     Nominal mounting positions, fasteners omitted" if drive else "135 across plates    /    201.5 high    /    38 deep    /    89 between seams     •     Chassis only, exploded view at reduced scale",26)
sheet.save(FILE.with_name("V1_Drivetrain.png" if drive else "V1_Chassis.png" if assembly else "V1_Views.png"))
