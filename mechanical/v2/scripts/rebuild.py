"""Rebuild only the selected design from V1. Intermediate FreeCAD documents are temporary."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os, shutil, subprocess, sys

root=Path(__file__).resolve().parents[1]
stages='studies forms panel b2_joints b2_recess b2_compact retention battery_bay saddle install_build service12'.split()

def rebuild(target):
    with TemporaryDirectory(prefix='B2-build-') as tmp:
        base=Path(tmp)
        work=base/'v2'
        scripts=work/'scripts'
        scripts.mkdir(parents=True)
        (base/'v1').symlink_to(root.parent/'v1',target_is_directory=True)
        for n in range(2,13):
            (work/'concepts'/f'review{n}').mkdir(parents=True)
        (work/'concepts/review10/trial').mkdir()
        for name in stages:
            compile((root/"scripts"/(name+".py")).read_text(),name,"exec")
            shutil.copyfile(root/'scripts'/(name+'.py'),scripts/(name+'.py'))
        env=dict(os.environ,QT_QPA_PLATFORM='offscreen',FREECAD_USER_HOME=tmp,
                 FREECAD_USER_DATA=tmp,FREECAD_USER_TEMP=tmp)
        for name in stages:
            print('Building',name,flush=True)
            subprocess.run([sys.executable,str(scripts/(name+'.py'))],cwd=work,env=env,check=True)
        shutil.copyfile(work/'concepts/review12/B2_Service.FCStd',target)

if __name__=='__main__':
    rebuild(root/'concepts/review12/B2_Service.FCStd')
