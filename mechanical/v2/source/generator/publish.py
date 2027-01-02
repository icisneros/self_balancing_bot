from assembly import *
import assembly_tree
from part_library import save_links
from export_stl import export

out=Path('../baseline').resolve()
placed={g:[(installed(s),c) for s,c in seq] for g,seq in data.items()}
save_links(out,bodies,assembly_tree.components(placed))
middle=C([bodies[name].Shape for _,name,*_ in JOBS[3:8]])
middle.exportStep(str(out/'middle_module.step'))
r=Part.read(str(out/'middle_module.step'))
assert r.isValid() and len(r.Solids)==5
export(bodies)
