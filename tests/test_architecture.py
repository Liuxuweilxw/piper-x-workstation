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

    def test_jog_clearance_guard_and_dof_support(self) -> None:
        from services.controller import Controller

        c = Controller()
        # 7-DOF NERO simulator allows jogging joint index 6 (7th axis)
        c.command('set_model', {'model': 'nero', 'rev': c.rev})
        c.command('jog', {'joint': 6, 'delta': 1.0, 'rev': c.rev})
        self.assertAlmostEqual(c.data['q'][6], 1.0)
        with self.assertRaises(Refused):
            c.command('jog', {'joint': 7, 'delta': 1.0, 'rev': c.rev})

        # 6-DOF PiPER X blocks jogs that further push a low pose below the tabletop floor
        c.command('set_model', {'model': 'piper_x', 'rev': c.rev})
        c.data['q'] = [0.0, 120.0, -35.0, 0.0, 0.0, 0.0]
        from core.safety import fk_min_z

        self.assertLess(fk_min_z(c.data['q']), 0.0)
        with self.assertRaises(Refused):
            c.command('jog', {'joint': 1, 'delta': 2.0, 'rev': c.rev})

    def test_depth_stream_delta_since_and_no_gate_deadlock(self) -> None:
        with Station() as server:
            server.depth._color_frame = (b'abc', 'image/jpeg', 2, 1, 42)
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                # Hold Station.gate in this thread to confirm /depth/color never deadlocks on it!
                with server.gate:
                    req_new = Request(
                        server.origin + '/depth/color?since=41',
                        headers={'X-Session': server.secret},
                    )
                    with urlopen(req_new, timeout=2) as r:
                        self.assertEqual(r.status, 200)
                        self.assertEqual(r.headers.get('X-Frame-Id'), '42')

                    req_same = Request(
                        server.origin + '/depth/color?since=42',
                        headers={'X-Session': server.secret},
                    )
                    with urlopen(req_same, timeout=2) as r:
                        self.assertEqual(r.status, 204)
            finally:
                server.shutdown()
                t.join(timeout=2)

    def test_multi_point_kabsch_recovers_rotation_and_translation(self) -> None:
        from core.kinematics import fk_transform, mat4_mul, rpy_to_matrix, solve_pose_ik_best
        from services.hand_eye import DEFAULT_HAND_EYE, calibrate_multi_point

        # Ground-truth tilted extrinsics (different from DEFAULT_HAND_EYE by +6 deg rx, -4 deg ry, +5 deg rz)
        true_fc = {'x_mm': 8.5, 'y_mm': -58.0, 'z_mm': 42.0, 'rx_deg': -9.0, 'ry_deg': -4.0, 'rz_deg': 5.0}
        r_true = rpy_to_matrix(true_fc['rx_deg'], true_fc['ry_deg'], true_fc['rz_deg'])
        t_fc_true = [
            [r_true[0][0], r_true[0][1], r_true[0][2], true_fc['x_mm'] / 1000.0],
            [r_true[1][0], r_true[1][1], r_true[1][2], true_fc['y_mm'] / 1000.0],
            [r_true[2][0], r_true[2][1], r_true[2][2], true_fc['z_mm'] / 1000.0],
            [0.0, 0.0, 0.0, 1.0],
        ]

        # Synthesize 4 non-coplanar reachable touch poses and back-project their TCP into camera optical frame
        from core.kinematics import fk_tcp_pose_mm_deg

        q_obs = [0.0, 50.0, -68.0, 10.0, 0.0, 0.0]
        t_bf = fk_transform(q_obs)
        t_bc = mat4_mul(t_bf, t_fc_true)
        touch_qs = [
            [0.0, 60.0, -70.0, 10.0, 0.0, 0.0],
            [20.0, 55.0, -65.0, -15.0, 0.0, 0.0],
            [-22.0, 72.0, -82.0, 25.0, 0.0, 0.0],
            [12.0, 48.0, -88.0, -25.0, 15.0, 0.0],
        ]
        samples = []
        for qt in touch_qs:
            tcp = fk_tcp_pose_mm_deg(qt)
            assert tcp is not None
            diff = [tcp[i] / 1000.0 - t_bc[i][3] for i in range(3)]
            cp_mm = [
                round((t_bc[0][col] * diff[0] + t_bc[1][col] * diff[1] + t_bc[2][col] * diff[2]) * 1000.0, 3)
                for col in range(3)
            ]
            samples.append({'q_obs': q_obs, 'cam_xyz_mm': cp_mm, 'q_touch': qt})

        res = calibrate_multi_point(samples, DEFAULT_HAND_EYE)
        self.assertTrue(res['ok'], res)
        self.assertGreater(res['before_rms_mm'], 10.0)
        self.assertLess(res['after_rms_mm'], 0.8)
        fc = res['config']['flange_to_cam']
        self.assertAlmostEqual(fc['x_mm'], true_fc['x_mm'], delta=1.5)
        self.assertAlmostEqual(fc['y_mm'], true_fc['y_mm'], delta=1.5)
        self.assertAlmostEqual(fc['z_mm'], true_fc['z_mm'], delta=1.5)

    def test_depth_camera_watchdog_stops_on_no_frames(self) -> None:
        from hardware.depth_camera import DepthCamera

        class FakeOb:
            def call(self, name, *args):
                if name == 'ob_pipeline_wait_for_frameset':
                    return None
                return None

            def quiet_call(self, name, *args):
                return None

        cam = DepthCamera()
        cam._ob = FakeOb()  # type: ignore[assignment]
        cam._pipeline = object()
        cam._running = True
        cam.STARTUP_FRAME_TIMEOUT_S = 0.05
        cam._stop_evt.clear()
        cam._loop()
        self.assertFalse(cam._running)
        self.assertIn('未收到有效帧', cam._error)


if __name__ == '__main__':
    unittest.main()
