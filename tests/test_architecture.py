"""Architecture contract tests: layer DAG invariants, facades, security headers, atomic I/O, and JS parity."""
from __future__ import annotations

import ast
import json
from pathlib import Path
import re
import sys
import tempfile
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

APP_DIR = Path(__file__).resolve().parents[1] / 'app'
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from core.config import PIPER_X_MDH, atomic_write_json
from core.errors import DepthError, RecorderError, Refused, StationError
from server.station import Station


def _imported_top_packages(py_file: Path) -> set[str]:
    tree = ast.parse(py_file.read_text(encoding='utf-8'), filename=str(py_file))
    pkgs: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                pkgs.add(alias.name.split('.')[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            pkgs.add(node.module.split('.')[0])
    return pkgs


class ArchitectureTests(unittest.TestCase):
    def test_strict_acyclic_layer_dependencies(self) -> None:
        forbidden = {
            'core': {'hardware', 'services', 'server', 'arm', 'demos', 'depth', 'hand_eye', 'recorder', 'main'},
            'hardware': {'services', 'server', 'arm', 'demos', 'depth', 'hand_eye', 'recorder', 'main'},
            'services': {'server', 'arm', 'demos', 'depth', 'hand_eye', 'recorder', 'main'},
            'server': {'arm', 'demos', 'depth', 'hand_eye', 'recorder', 'main'},
        }
        for layer, banned in forbidden.items():
            for py_file in (APP_DIR / layer).glob('*.py'):
                imports = _imported_top_packages(py_file)
                overlap = imports & banned
                self.assertFalse(
                    overlap,
                    f'Layer violation in {layer}/{py_file.name}: forbidden imports {sorted(overlap)}',
                )

    def test_domain_exception_hierarchy(self) -> None:
        for cls in (Refused, DepthError, RecorderError):
            self.assertTrue(issubclass(cls, StationError))

    def test_legacy_facades_reexport_canonical_symbols(self) -> None:
        import arm
        import demos
        import depth
        import hand_eye
        import main
        import recorder
        from hardware.arm_driver import Hardware
        from hardware.depth_camera import DepthCamera
        from services.controller import Controller
        from services.recorder import DatasetRecorder

        self.assertIs(arm.Controller, Controller)
        self.assertIs(arm.Hardware, Hardware)
        self.assertIs(arm.Refused, Refused)
        self.assertIs(depth.DepthCamera, DepthCamera)
        self.assertIs(depth.DepthError, DepthError)
        self.assertIs(recorder.DatasetRecorder, DatasetRecorder)
        self.assertIs(main.Station, Station)
        self.assertTrue(callable(demos.solve_pose_ik_best))
        self.assertTrue(callable(hand_eye.plan_vision_target))

    def test_atomic_write_json_persists_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / 'nested' / 'config.json'
            payload = {'x_mm': 12.5, 'note': '中文测试', 'calibrated': True}
            atomic_write_json(target, payload)
            self.assertEqual(json.loads(target.read_text(encoding='utf-8')), payload)
            # No stray temp files should remain in directory
            self.assertEqual([p.name for p in target.parent.iterdir()], ['config.json'])

    def test_http_js_modules_security_headers_and_malformed_json(self) -> None:
        with Station() as server:
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                # 1. Serve modular ES files under /js/ with strict security headers
                with urlopen(server.origin + '/js/kinematics.js') as r:
                    self.assertEqual(r.status, 200)
                    self.assertIn('PIPER_X_MDH', r.read().decode('utf-8'))
                    self.assertEqual(r.headers.get('X-Frame-Options'), 'DENY')
                    self.assertEqual(r.headers.get('Referrer-Policy'), 'no-referrer')
                    self.assertEqual(r.headers.get('X-Content-Type-Options'), 'nosniff')

                # 2. Traversal attempts under /js/ must be rejected with 404
                for bad in ('/js/../main.py', '/js/..%2f..%2fStart.cmd', '/js/nonexistent.js'):
                    with self.assertRaises(HTTPError) as ctx:
                        urlopen(server.origin + bad)
                    self.assertEqual(ctx.exception.code, 404)

                # 3. Malformed JSON to POST /api must cleanly return HTTP 400 (not 500)
                req = Request(
                    server.origin + '/api',
                    data=b'{bad json',
                    headers={
                        'Origin': server.origin,
                        'X-Session': server.secret,
                        'Content-Type': 'application/json',
                    },
                )
                with self.assertRaises(HTTPError) as ctx:
                    urlopen(req)
                self.assertEqual(ctx.exception.code, 400)
            finally:
                server.shutdown()
                t.join(timeout=2)

    def test_python_and_js_mdh_parameters_match(self) -> None:
        js_src = (APP_DIR / 'web' / 'js' / 'kinematics.js').read_text(encoding='utf-8')
        m = re.search(r'export const PIPER_X_MDH\s*=\s*\[(.*?)\n\]', js_src, re.S)
        self.assertIsNotNone(m, 'PIPER_X_MDH table missing in js/kinematics.js')
        rows = re.findall(r'\[([^\[\]]+)\]', m.group(1))
        self.assertEqual(len(rows), len(PIPER_X_MDH))
        env = {'Math': type('M', (), {'PI': 3.141592653589793})()}
        for idx, (row_str, py_row) in enumerate(zip(rows, PIPER_X_MDH)):
            js_vals = [float(eval(part.strip(), {'__builtins__': {}}, env)) for part in row_str.split(',')]
            for k in range(4):
                self.assertAlmostEqual(js_vals[k], py_row[k], places=9, msg=f'MDH mismatch at link {idx} col {k}')


if __name__ == '__main__':
    unittest.main()
