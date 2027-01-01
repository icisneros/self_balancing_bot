"""Extract only the mechanical inputs. No archive contents are unpacked to disk."""
import io,zipfile,tarfile,hashlib,subprocess,json,re,sys
from pathlib import Path
z=zipfile.ZipFile(sys.argv[1])
odb=z.read('ODB-28163_E.tgz')
t=tarfile.open(fileobj=io.BytesIO(odb))
def get(name):
 raw=t.extractfile('odb-28163/steps/pcb/'+name).read()
 if name.endswith('.Z'):raw=subprocess.check_output(['gzip','-dc'],input=raw)
 return raw.decode('latin1')
profile=get('profile')
assert 'OB -0.3385 -0.111 I' in profile and 'OC -0.5885 0.139 -0.3385 0.139 Y' in profile and 'OC 2.6115 1.739 2.3615 1.739 Y' in profile
dr=get('layers/drill/features')
tools={a:float(b)/1000 for a,b in re.findall(r'^\$(\d+) r([.\d]+)',dr,re.M)}
holes=[]
for s in dr.splitlines():
 if s.startswith('P '):
  _,u,v,k,*_=s.split()
  if tools[k]>=.028:holes.append([float(u),float(v),tools[k]])
grb=zipfile.ZipFile(io.BytesIO(z.read('GRB-28163_E.zip')))
tap=grb.read('GRB-28163/ncdrill-1-4.tap').decode()
assert '125.000000 Tolerance = +3.000000/-3.000000 NON_PLATED MILS Quantity = 4' in tap
nc=sorted((int(x)/1e5,int(y)/1e5) for x,y in re.findall(r'X(-?\d+)Y(-?\d+)',tap.split('M00')[-2]))
assert len(nc)==4 and nc==sorted((u,v) for u,v,d in holes if d==.125)
refs={}
for s in get('layers/comp_+_top/components.Z').splitlines():
 if s.startswith('CMP '):
  _,k,u,v,r,m,name,*_=s.split()
  obj=dict(xy=[float(u),float(v)],rotation=float(r),pins=[])
  if name in 'J1 J2 J3 J4 J9 J13 J15 J21 J22 J26 SW1 SW2 SW3 U5 U8 U13 U14'.split():refs[name]=obj
 elif s.startswith('TOP '):obj['pins'].append(list(map(float,s.split()[2:4])))
 elif s.startswith('PRP HEIGHT '):obj['height']=s.split("'")[1]
for k,v in refs.items():
 if k not in ['J1','J2','J3','J4','J9','J13']:v.pop('pins')
assert sum(len(refs[k]['pins']) for k in ['J1','J2','J3','J4'])==64
Path('controller.json').write_text(json.dumps(dict(odb_sha256=hashlib.sha256(odb).hexdigest(),bounds=[-.5885,-.111,2.6115,1.989],radius=.25,holes=holes,components=refs),indent=1)+'\n')
print(nc,len(holes),list(refs))
