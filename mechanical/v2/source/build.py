"""Generate the active design in isolation. Never write to the source tree."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile


def equivalent(saved, actual):
    """Allow numerical noise from the geometry kernel in clearance reports."""
    if isinstance(saved, dict) and isinstance(actual, dict):
        return saved.keys() == actual.keys() and all(
            equivalent(value, actual[key]) for key, value in saved.items())
    if isinstance(saved, list) and isinstance(actual, list):
        return len(saved) == len(actual) and all(map(equivalent, saved, actual))
    if isinstance(saved, float) and isinstance(actual, (float, int)):
        return abs(saved - actual) < 1e-6
    return saved == actual


def build(source, result, action, freecad):
    code = source / 'source'
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        work = root / 'work'
        work.mkdir()
        dest = root / 'baseline'
        for name in ('controller.json', 'shield.json'):
            shutil.copy2(code / 'inputs' / name, work)
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(map(str, [
                       freecad / 'lib', code / 'geometry', code / 'generator'])),
                   QT_QPA_PLATFORM='offscreen', FREECAD_USER_HOME=tmp,
                   FREECAD_USER_DATA=tmp, FREECAD_USER_TEMP=tmp,
                   PYTHONDONTWRITEBYTECODE='1')
        for name in ('PYTHONHOME', 'PYTHONOPTIMIZE'):
            env.pop(name, None)

        def run(script):
            print('A1-E', script.name, flush=True)
            with (result / 'build.log').open('a') as log:
                print('Running', script, file=log, flush=True)
                subprocess.run([freecad / 'bin/python', '-u', script], cwd=work, env=env,
                               check=True, stdout=log, stderr=subprocess.STDOUT)

        shutil.copytree(source / 'parts', root / 'parts', ignore=shutil.ignore_patterns(
            '*.FCBak', '.DS_Store', '*.FCStd[0-9]*'))
        if action == 'stl':
            run(code / 'generator/export_stl.py')
            for folder in ('baseline', 'stl_files'):
                shutil.copytree(root / folder, result / folder)
            print('PASS A1-E STL', result, flush=True)
            return

        # Chassis coordinates and library paths are shared with the archived workflow.
        shutil.copytree(source.parent / 'common/components', root / 'common/components')
        scripts = root / 'seed/scripts'
        scripts.mkdir(parents=True)
        run(Path(shutil.copy2(code / 'geometry/chassis.py', scripts)))
        shutil.move(root / 'seed/assembly/B2_Service.FCStd', work / 'chassis.FCStd')
        if action == 'rebuild':
            dest.mkdir()
            shutil.copy2(source / 'baseline/README.md', dest)
        else:
            shutil.copytree(source / 'baseline', dest, ignore=shutil.ignore_patterns(
                '__pycache__', '*.FCBak', '.DS_Store', '*.FCStd[0-9]*'))

            shutil.copytree(source / 'stl_files', root / 'stl_files',
                            ignore=shutil.ignore_patterns('.DS_Store'))

        for stage in ('battery', 'upright', 'ports', 'motor', 'radio', 'mounts'):
            run(code / 'geometry' / (stage + '.py'))
        if action == 'rebuild':
            run(code / 'generator/publish.py')
            run(code / 'generator/link_views.py')
            run(code / 'generator/overview.py')
        for stage in ('audit', 'service', 'verify_baseline'):
            run(code / 'generator' / (stage + '.py'))
        # Verification must catch missing or stale saved reports, even though
        # the CAD checks above generate replacement reports in the sandbox.
        if action != 'rebuild':
            for name in ('audit.json', 'service.json'):
                saved = json.loads((source / 'baseline' / name).read_text())
                actual = json.loads((dest / name).read_text())
                if not equivalent(saved, actual):
                    raise ValueError(f'Saved report differs from generated {name}')
        shutil.copytree(root / 'parts', result / 'parts')
        shutil.copytree(dest, result / 'baseline')
        shutil.copytree(root / 'stl_files', result / 'stl_files')
        if action == 'release':
            archive = result / 'baseline.zip'
            with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as z:
                for folder in ('baseline', 'parts', 'stl_files'):
                    for path in sorted((result / folder).rglob('*')):
                        if path.is_file():
                            z.write(path, path.relative_to(result))
            with zipfile.ZipFile(archive) as z:
                if z.testzip() is not None:
                    raise ValueError('Invalid baseline archive')
        print('PASS A1-E', result, flush=True)
