"""Run in isolation through mechanical/common/build.py. No source CAD is overwritten."""
from pathlib import Path
import os, shutil, subprocess, tempfile, zipfile

def build(source, result, action, freecad):
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)/'v2'
        cad = root/'concepts/a1_k64f'
        dest = root/'baseline'
        for rel in ('scripts/frdm_stack.py','scripts/views.py','analysis/BatteryStudy.FCStd',
                    'concepts/a1_three_posts/board.json','concepts/a1_three_posts/A1-E-3.FCStd',
                    'concepts/a1_k64f/datums.json'):
            (root/rel).parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(source/rel, root/rel)
        for f in (source/'concepts/a1_k64f').glob('*.py'):
            shutil.copy2(f,cad)
        if action=='rebuild':
            dest.mkdir()
            for name in ('README.md','build.py'):
                shutil.copy2(source/'baseline'/name,dest)
        else:
            shutil.copytree(source/'baseline',dest,ignore=shutil.ignore_patterns('__pycache__','*.FCBak','.DS_Store'))
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(map(str,[freecad/'lib',root/'scripts'])),
                   QT_QPA_PLATFORM='offscreen',FREECAD_USER_HOME=tmp,FREECAD_USER_DATA=tmp,
                   FREECAD_USER_TEMP=tmp,PYTHONDONTWRITEBYTECODE='1',BOT_MECHANICAL_REVISION='A1-E')
        for name in ['PYTHONHOME','PYTHONOPTIMIZE']:
            env.pop(name,None)
        def run(script):
            print('A1-E',script,flush=True)
            with (result/'build.log').open('a') as log:
                subprocess.run([freecad/'bin/python','-u',script+'.py'],cwd=cad,env=env,
                               check=True,stdout=log,stderr=subprocess.STDOUT)
        if action=='rebuild':
            run('publish')
            run('overview')
        run('audit')
        run('service')
        run('verify_baseline')
        if action=='release':
            archive=shutil.make_archive(str(result/'V2-A1-E'),'zip',root,'baseline')
            with zipfile.ZipFile(archive) as z:
                if z.testzip() is not None:
                    raise ValueError('Invalid A1-E archive')
        shutil.copytree(dest,result/'baseline')
        print('PASS A1-E',result,flush=True)
