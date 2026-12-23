"""Build the portable archive from the pinned source checkouts and Windows wheels."""
import shutil
import sys
import tempfile
import zipfile
import subprocess
from pathlib import Path

base = Path(__file__).resolve().parent
deps = Path(sys.argv[1])
with tempfile.TemporaryDirectory() as scratch:
    root = Path(scratch)/'PiPER-X'
    runtime = root/'runtime'
    with zipfile.ZipFile(deps/'win.zip') as z:
        z.extractall(runtime)
    (runtime/'_wmi.pyd').unlink()
    (runtime/'python313._pth').write_text('python313.zip\n.\n../app\n')
    for w in ['python_can-4.6.1-py3-none-any','packaging-26.4-py3-none-any',
              'typing_extensions-4.16.0-py3-none-any','wrapt-1.17.3-cp313-cp313-win_amd64']:
        with zipfile.ZipFile(deps/'wheels'/(w+'.whl')) as z:
            z.extractall(runtime)
    ignore = shutil.ignore_patterns('__pycache__','*.pyc')
    for src,package,commit in [('sdk','pyAgxArm','d90e234ba8e408cfa964b38aa9120b3131fc9f85'),
                              ('plugin','agx_cando','fbd76e5c3e6b6d9b30eeb0610c5b595994d8ad94')]:
        repo=deps/src
        if subprocess.check_output(['git','rev-parse','HEAD'],cwd=repo,text=True).strip()!=commit:
            sys.exit('Wrong version: '+src)
        shutil.copytree(repo/package,runtime/package,ignore=ignore)
        shutil.copyfile(repo/'LICENSE',runtime/(package+'.LICENSE'))
    d=runtime/'python_can_agx_cando-0.1.0.dist-info'
    d.mkdir()
    (d/'entry_points.txt').write_text('[can.interface]\nagx_cando = agx_cando.bus:AgxCandoBus\n')
    (d/'METADATA').write_text('Metadata-Version: 2.1\nName: python-can-agx-cando\nVersion: 0.1.0\n')
    for folder in ('app','tests'):
        shutil.copytree(base/folder,root/folder,ignore=ignore)
    for file in ('Start.cmd','build.py','使用说明.txt','第三方组件.txt'):
        shutil.copyfile(base/file,root/file)
    with zipfile.ZipFile(base/'PiPER-X-Windows-x64.zip','w',zipfile.ZIP_DEFLATED) as z:
        for file in sorted(root.rglob('*')):
            if file.is_file():
                z.write(file,file.relative_to(root.parent))
