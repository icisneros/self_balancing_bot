"""Extract mechanical reference data from the Adafruit v2.3 BRD and check net names against SCH."""
import xml.etree.ElementTree as ET
from pathlib import Path
import math,json,sys,hashlib
brd,sch=map(Path,sys.argv[1:])
root=ET.parse(brd);board=root.find('.//board');circuit=ET.parse(sch)
def xy(t):return [float(t.get(a)) for a in ('x','y')]
def part(e):
 p=board.find(f"libraries/library[@name='{e.get('library')}']/packages/package[@name='{e.get('package')}']")
 x,y=xy(e);angle=int(e.get('rot','R0').split('R')[1])
 def pad(t):
  dx,dy=xy(t);a=math.radians(angle)
  return [round(x+dx*math.cos(a)-dy*math.sin(a),5),round(y+dx*math.sin(a)+dy*math.cos(a),5)]
 pads={t.get('name'):pad(t)+[float(t.get('drill')),float(t.get('diameter','1.8'))] for t in p.findall('pad')}
 metal=[pad(t)+[float(t.get(k)) for k in (['dy','dx'] if angle%180 else ['dx','dy'])] for t in p.findall('smd')]
 return dict(at=[x,y,angle],package=e.get('package'),pads=pads,metal=metal)
components={t.get('name'):part(t) for t in board.findall('elements/element') if t.get('rot','')[0:1]!='M'}
edges=[t for t in board.findall('plain/wire') if t.get('layer')=='20']
assert all((a.get('x2'),a.get('y2'))==(b.get('x1'),b.get('y1')) for a,b in zip(edges,edges[1:]+edges[:1]))
holes=[xy(t)+[float(t.get('drill'))] for t in board.findall('plain/hole')]
vias=[xy(t)+[float(t.get('drill')),float(t.get('diameter','1.75'))] for t in board.findall('.//via') if float(t.get('drill'))>=.9]
signals={a.get('element')+'.'+a.get('pad'):t.get('name') for t in board.findall('.//signal') for a in t.findall('contactref') if a.get('element') in ['JP2','JP3','MPOWER','J1']}
nets={t.get('name') for t in circuit.findall('.//net')}
assert set(signals.values())<=nets
data=dict(source='https://github.com/adafruit/Adafruit-Motor-Shield-V2-PCB',sha256=[hashlib.sha256(p.read_bytes()).hexdigest() for p in (brd,sch)],outline=[[float(e.get(k)) for k in ['x1','y1']] for e in edges],holes=holes,proto=vias,parts=components,signals=signals)
Path('shield.json').write_text(json.dumps(data,indent=1)+'\n')
print(holes,len(vias),signals)
