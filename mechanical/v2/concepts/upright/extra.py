# Reuse the mesh cache and explode only the door to show the service path.
from pathlib import Path
src=Path('build.py').read_text().split('for n,kz,top in')[0]
exec(src)
views.items=[views.mesh(o.Shape,o.Tint) for o in d.Objects if hasattr(o,'Tint') and o.Module not in ('Routing','Carrier','TrayClamps')]
views.render((1,-.56,.28),0,3.6).save('/tmp/u0closed.png')
for n,kz,top in [(1,119,188),(2,74,210),(3,125,212)]:
 nose=39 if n==1 else 35;data={};delta=top-142
 casing();fit()
 views.items=[]
 for g,items in data.items():
  if g in ('Base','Crown'):continue
  for a,c in items:
   _,_,m,col=views.mesh(a,c)
   views.items.append((g,0,m+[152 if g=='Clamps' else 104 if g=='Door' else 0,0,0],col))
 views.render((1,-.16,.08),0,6) if False else None
 views.render((1,-1.47,.46),0,4.4).save(f'/tmp/u{n}service.png')
 views.items=[a for a in views.items if a[0] not in ('Clamps','Door')]
 views.render((1,-.16,.08),0,6).save(f'/tmp/u{n}detail.png')
