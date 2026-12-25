"""Export B2 Rev 12 solids in bed coordinates. Use FreeCAD's bundled Python."""
from tempfile import TemporaryDirectory
import FreeCAD as App
import Part, Mesh, MeshPart
import json, shutil, zipfile
from pathlib import Path

root=Path(__file__).resolve().parents[1]
dest=root/'stl_files'
X,Y=App.Vector(1,0,0),App.Vector(0,1,0)
# Output stem, source objects, rotation axis and angle, quantity.
jobs=[
    ('01_MotorTub',['MotorTub'],X,0,1),
    ('02_LeftMotorPlate',['EndPlate001'],X,90,1),
    ('03_RightMotorPlate',['EndPlate'],X,-90,1),
    ('04_MiddleFrame',['Frame'],Y,-90,1),
    ('05_MiddleCover',['SeatedCover','FlushField'],Y,90,1),
    ('06_ElectronicsTray',['RigidTray'],Y,-90,1),
    ('07_RockerKeeper',['BezelKeeper'],X,90,1),
    ('08_BluetoothBridge',['RadioBridge'],Y,90,1),
    ('09_BatteryCrown',['CrownFrame'],Y,-90,1),
    ('10_BatteryHatch',['BatteryFace'],Y,90,1),
    ('optional/IMU_InsulatingRing_x2',['InsulatingRing'],Y,-90,2),
]
def export(doc,tmp):
    manifest={}
    for stem,names,axis,angle,qty in jobs:
        solids=[doc.getObject(n).Shape.copy() for n in names]
        a=solids[0]
        for s in solids[1:]:
            a=a.fuse(s).removeSplitter()
        assert a.isValid() and len(a.Solids)==1 and abs(a.Volume-sum(s.Volume for s in solids))<.001,stem
        if angle:a.rotate(App.Vector(),axis,angle)
        b=a.optimalBoundingBox(False)
        a.translate(App.Vector(-b.XMin,-b.YMin,-b.ZMin))
        path=tmp/(stem+'.stl')
        path.parent.mkdir(parents=True,exist_ok=True)
        mesh=MeshPart.meshFromShape(Shape=a,LinearDeflection=.025,AngularDeflection=.15,Relative=False)
        mesh.write(str(path))
        check=Mesh.Mesh(str(path))
        size=[b.XLength,b.YLength,b.ZLength]
        m=check.BoundBox
        error=abs(check.Volume/a.Volume-1)
        checks=[check.isSolid(),check.countComponents()==1,not check.hasNonManifolds(),
                not check.hasSelfIntersections(),error<.002,abs(m.ZMin)<.001,
                all(abs(actual-expected)<.03 for actual,expected in zip((m.XLength,m.YLength,m.ZLength),size))]
        print(stem,checks,check.CountFacets,round(error*100,5),flush=True)
        assert all(checks),stem
        manifest[stem+'.stl']=dict(objects=names,quantity=qty,size_mm=[round(x,3) for x in size],
            facets=check.CountFacets,volume_mm3=round(check.Volume,4),volume_error_percent=round(error*100,5))
    (tmp/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')

def main():
    doc=App.openDocument(str(root/'concepts/review12/B2_Service.FCStd'))
    with TemporaryDirectory() as folder:
        tmp=Path(folder)
        export(doc,tmp)
        for path in tmp.rglob('*'):
            if path.is_file():
                out=dest/path.relative_to(tmp)
                out.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(path,out)
        with zipfile.ZipFile(dest/'B2_Rev12_STLs.zip','w',zipfile.ZIP_DEFLATED) as z:
            for path in sorted(tmp.rglob('*')):
                if path.is_file():z.write(path,path.relative_to(tmp))
            if (dest/'README.md').exists():z.write(dest/'README.md','README.md')
    App.closeDocument(doc.Name)
if __name__=='__main__':main()
