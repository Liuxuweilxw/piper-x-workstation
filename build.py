"""Build the portable Windows x64 workstation archive from pinned checkouts and wheels."""
from __future__ import annotations

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

WHEELS: tuple[str, ...] = (
    'python_can-4.6.1-py3-none-any',
    'packaging-26.4-py3-none-any',
    'typing_extensions-4.16.0-py3-none-any',
    'wrapt-1.17.3-cp313-cp313-win_amd64',
)
PINNED_REPOS: tuple[tuple[str, str, str], ...] = (
    ('sdk', 'pyAgxArm', 'd90e234ba8e408cfa964b38aa9120b3131fc9f85'),
    ('plugin', 'agx_cando', 'fbd76e5c3e6b6d9b30eeb0610c5b595994d8ad94'),
)
REQUIRED_ROOT_FILES: tuple[str, ...] = ('Start.cmd', 'build.py', 'README.md', 'pyproject.toml')
OPTIONAL_ROOT_FILES: tuple[str, ...] = ('CONTRIBUTING.md', '使用说明.txt', '第三方组件.txt')


def build_archive(base: Path, deps: Path) -> Path:
    ignore = shutil.ignore_patterns('__pycache__', '*.pyc', 'hand_eye.json')
    out_zip = base / 'PiPER-X-Windows-x64.zip'
    with tempfile.TemporaryDirectory() as scratch:
        root = Path(scratch) / 'PiPER-X'
        runtime = root / 'runtime'
        with zipfile.ZipFile(deps / 'win.zip') as zf:
            zf.extractall(runtime)
        wmi_pyd = runtime / '_wmi.pyd'
        if wmi_pyd.exists():
            wmi_pyd.unlink()
        (runtime / 'python313._pth').write_text('python313.zip\n.\n../app\n', encoding='utf-8')
        for wheel in WHEELS:
            with zipfile.ZipFile(deps / 'wheels' / f'{wheel}.whl') as zf:
                zf.extractall(runtime)
        for src, package, commit in PINNED_REPOS:
            repo = deps / src
            head = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=repo, text=True).strip()
            if head != commit:
                sys.exit(f'Wrong version for {src}: expected {commit}, got {head}')
            shutil.copytree(repo / package, runtime / package, ignore=ignore)
            shutil.copyfile(repo / 'LICENSE', runtime / f'{package}.LICENSE')
        dist_info = runtime / 'python_can_agx_cando-0.1.0.dist-info'
        dist_info.mkdir()
        (dist_info / 'entry_points.txt').write_text(
            '[can.interface]\nagx_cando = agx_cando.bus:AgxCandoBus\n',
            encoding='utf-8',
        )
        (dist_info / 'METADATA').write_text(
            'Metadata-Version: 2.1\nName: python-can-agx-cando\nVersion: 0.1.0\n',
            encoding='utf-8',
        )
        for folder in ('app', 'tests', 'docs'):
            src_dir = base / folder
            if src_dir.is_dir():
                shutil.copytree(src_dir, root / folder, ignore=ignore)
        for fname in REQUIRED_ROOT_FILES:
            shutil.copyfile(base / fname, root / fname)
        for fname in OPTIONAL_ROOT_FILES:
            src_file = base / fname
            if src_file.is_file():
                shutil.copyfile(src_file, root / fname)
        with zipfile.ZipFile(out_zip, 'w', zipfile.ZIP_DEFLATED) as zf:
            for file in sorted(root.rglob('*')):
                if file.is_file():
                    zf.write(file, file.relative_to(root.parent))
    return out_zip


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit('Usage: python build.py <deps_dir>')
    base = Path(__file__).resolve().parent
    deps = Path(sys.argv[1])
    archive = build_archive(base, deps)
    print(f'Built portable archive: {archive}')


if __name__ == '__main__':
    main()
