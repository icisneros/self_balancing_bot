"""Run one design in isolation. Original CAD and released drawings are never overwritten."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
IGNORE = shutil.ignore_patterns('*.FCBak', '__pycache__', '.DS_Store', '*.pyc', '*.FCStd[0-9]*')


def package(target, base, files, temp):
    with zipfile.ZipFile(target, 'w', zipfile.ZIP_DEFLATED) as z:
        for path in files:
            z.write(path, path.relative_to(base))
    with zipfile.ZipFile(target) as z:
        if z.testzip() is not None:
            raise ValueError(f'Bad package {target}')
        z.extractall(temp/target.stem)
    return temp/target.stem


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', choices=['v1','v2'])
    parser.add_argument('action', choices=['rebuild','verify','drawings','release','guide','stl'])
    parser.add_argument('--rev13',action='store_true',help='Use the archived V2 B2 workflow')
    args = parser.parse_args()
    if args.action=='guide' and args.design!='v2':
        parser.error('Only V2 has a picture guide')
    if args.action=='stl' and (args.design!='v2' or args.rev13):
        parser.error('The STL-only action uses the active V2 parts library')
    version = args.design
    first = version == 'v1'
    tag = version.upper()
    source = ROOT/version
    out = ROOT/'dist'
    out.mkdir(exist_ok=True)
    result = Path(tempfile.mkdtemp(prefix=f'{version}-{args.action}-', dir=out))
    print('Output',result,flush=True)
    fc = Path(os.getenv('FREECAD_ROOT','/Applications/FreeCAD.app/Contents/Resources'))
    exe = fc/'bin/python'
    if not first and not args.rev13 and args.action in ('verify','release','rebuild','stl'):
        import runpy
        runpy.run_path(str(source/'source/build.py'))['build'](source,result,args.action,fc)
        return
    current_drawings = not first and not args.rev13 and args.action == 'drawings'
    if not first and not current_drawings:
        source = source/'legacy/rev13'
        print('Historical B2 Rev 13 output. See v2/baseline for A1-E.',flush=True)
    if args.action not in ('verify','guide'):
        from importlib.util import find_spec
        if any(find_spec(name) is None for name in ('reportlab','pypdf')):
            parser.error('Install reportlab and pypdf in this Python environment. See common/README.md.')
    if not exe.exists():
        parser.error('Set FREECAD_ROOT to the FreeCAD directory containing bin/python and lib')
    with tempfile.TemporaryDirectory() as temp:
        tmp = Path(temp)
        work = tmp/version
        script_dir = 'source/drawing' if current_drawings else 'scripts'
        scripts = work/script_dir
        common = tmp/'common'
        shutil.copytree(source/script_dir, scripts, ignore=IGNORE)
        if not first and not current_drawings:
            # Archived scripts import the shared chassis generator as rebuild.
            shutil.copy2(ROOT/'v2/source/geometry/chassis.py', scripts/'rebuild.py')
        shutil.copytree(ROOT/'common',common,ignore=IGNORE)
        if first:
            shutil.copytree(source/'source',work/'source',ignore=IGNORE)
        for folder in ('parts','assembly','reference','measurements','analysis','documentation'):
            (work/folder).mkdir()
        env = dict(os.environ, PYTHONPATH=str(fc/'lib'), QT_QPA_PLATFORM='offscreen',
                   FREECAD_USER_HOME=temp, FREECAD_USER_DATA=temp, FREECAD_USER_TEMP=temp,
                   MPLCONFIGDIR=temp, PYTHONDONTWRITEBYTECODE='1')
        env.pop('PYTHONOPTIMIZE',None)
        env.pop('PYTHONHOME',None)

        def run(name,*params):
            script = common/'drawing/check_book.py' if name=='check_book' else scripts/(name+'.py')
            cmd = [exe,script,*params]
            if name == 'drawings':
                cmd[0] = sys.executable
            print(name,*params,flush=True)
            with (result/'build.log').open('a') as log:
                print('Running',*cmd,file=log,flush=True)
                subprocess.run(cmd,check=True,env=None if name=='drawings' else env,
                               cwd=work,stdout=log,stderr=subprocess.STDOUT)

        full = Path('assembly')/('V1_Full.FCStd' if first else 'B2_Service.FCStd')
        if args.action == 'guide':
            # Check that every shown move is clear, then draw the guide from the saved CAD.
            shutil.copy2(source/full,work/full)
            run('guide_steps')
            studio = tmp/'studio'
            subprocess.run([os.getenv('CXX','c++'),'-std=c++17','-O3',common/'drawing/studio.cpp','-o',studio],check=True)
            run('guide',studio,result/'V2_Assembly.pdf')
            print('PASS',result,flush=True)
            return
        if args.action == 'rebuild':
            if first:
                for step in ('build motor_mount bottom upper chassis drivetrain battery carrier '
                             'electronics finish_electronics electronics_camera rocker finish_rocker '
                             'power_install finish_power installation finish_installation').split():
                    run(step)
                run('finish_installation','--verify')
            else:
                run('rebuild')
                if (source/full).exists():
                    run('compare',source/full,work/full)
        elif current_drawings:
            (work/'source/generator').mkdir()
            shutil.copy2(source/'source/generator/part_library.py', work/'source/generator')
            for part in (source/'parts').glob('*.FCStd'):
                shutil.copy2(part,work/'parts')
            (work/'baseline').mkdir()
            shutil.copy2(source/'baseline/assembly.FCStd',work/'baseline')
        else:
            for folder in (['assembly','parts','reference'] if first else ['assembly']):
                for file in (source/folder).glob('*.FCStd'):
                    shutil.copy2(file,work/folder)

        if args.action != 'drawings':
            if first:
                for check in 'mount bottom upper chassis drive carrier battery electronics rocker installation full service'.split():
                    run('verify_'+check)
                if args.action=='rebuild':
                    for options in ([],['--assembly'],['--drive']):
                        run('views',*options)
                    for task in 'carrier_view electronics_view rocker_view battery_view installation_view service_view'.split():
                        run(task)
            else:
                run('retention_check','--service')
                run('drive_check')
                for task in 'service_check port_check service_samples export_stl service_views assembly_views'.split():
                    run(task)
                for ref in (source/'analysis').glob('*.json'):
                    copy=work/'analysis'/ref.name
                    if json.loads(ref.read_text())!=json.loads(copy.read_text()):
                        raise ValueError(f'Changed analysis {ref.name}')
                for name in ('prototypes/samples/Sizes_mm.json','stl_files/manifest.json'):
                    if not (source/name).exists():
                        continue
                    ref=json.loads((source/name).read_text())
                    new=json.loads((work/name).read_text())
                    if 'manifest' in name:
                        for data in (ref,new):
                            for part in data.values():
                                # Check mesh quality in export_stl. Compare nominal data here.
                                for k in ('facets','volume_mm3','volume_error_percent'):
                                    del part[k]
                    if new!=ref:
                        raise ValueError(f'Changed print set {name}')
            if args.action=='rebuild':
                for folder in ('assembly','parts','reference','measurements','analysis',
                               'documentation','stl_files','prototypes'):
                    if (work/folder).exists() and any((work/folder).iterdir()):
                        shutil.copytree(work/folder,result/folder,ignore=IGNORE)
        if args.action!='verify':
            geometry = tmp/'geometry.json'
            drawings = result/'drawings'
            model = work/'baseline' if current_drawings else work/full
            run('drawing_geometry',*([geometry] if first else [model,geometry]))
            run('drawings',geometry,drawings)
            run('drawing_book',drawings)
            book = tag+'_Drawings.FCStd'
            shutil.copyfile(drawings/book,tmp/book)
            run('check_book',tmp/book,'9' if first else '13')
        if args.action=='release':
            if first:
                audit=json.loads((source/'measurements/V1_Audit.json').read_text())
                files=[source/p for p in audit['verified_archive_members_sha256']]
                extracted=package(result/'V1_Full.zip',source,files,tmp)
                run('verify_full',extracted/full)
                run('verify_service',extracted/full)
            else:
                for folder,name in [('stl_files','B2_Rev13_STLs'),('prototypes/samples','Fit_samples')]:
                    base=work/folder
                    shutil.copyfile(source/folder/'README.md',base/'README.md')
                    package(result/(name+'.zip'),base,[p for p in base.rglob('*') if p.is_file()],tmp)
            bundle=tmp/'bundle'
            shutil.copytree(drawings,bundle/'drawings')
            if first:
                for folder in ('assembly','parts'):
                    shutil.copytree(work/folder,bundle/folder)
            else:
                (bundle/'assembly').mkdir()
                shutil.copyfile(work/full,bundle/full)
            extracted=package(result/(tag+'_Engineering.zip'),bundle,[p for p in bundle.rglob('*') if p.is_file()],tmp)

            if first:
                run('verify_full',extracted/full)
            else:
                run('compare',work/full,extracted/full)
        print('PASS',result,flush=True)

if __name__=='__main__':
    main()
