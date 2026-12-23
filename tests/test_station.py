"""Offline only. No real CAN device is opened in these tests."""
import math
import sys
import time
import unittest
import struct
import threading
from pathlib import Path
from unittest.mock import Mock, patch
from urllib.request import urlopen, Request
from urllib.error import HTTPError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'app'))
from arm import ARM_PROFILES, Controller, Hardware, Refused, _seg_min_z, detect_arm_hardware, fk_min_z, plan_safe_home
from demos import (
    CHICKEN_CENTER,
    DEMO_CATALOG,
    GRIPPER_TIP_LEN,
    _fk_T,
    build_chicken_head_demo,
    build_demo,
    build_wave_demo,
    fk_tcp_pose_mm_deg,
    solve_pose_ik,
)
from depth import DepthCamera, DepthError, encode_rgb_bmp, measure_depth_point
from hand_eye import (
    DEFAULT_HAND_EYE,
    calibrate_touch_offset,
    cam_to_base,
    load_hand_eye,
    plan_vision_target,
    save_hand_eye,
)
from main import Station
from recorder import DatasetRecorder, encode_depth_ply, encode_gray_png
import can
from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config


class Tests(unittest.TestCase):
    def setUp(self):
        self.c = Controller()

    def send(self, op, **kw):
        self.c.command(op,dict(kw,rev=self.c.rev))

    def test_limits_stop(self):
        for joint in range(6):
            self.send('jog',joint=joint,delta=1)
        for delta in [None,True,0,3,1.1,float('nan')]:
            with self.assertRaises(Refused):
                self.send('jog',joint=0,delta=delta)
        self.c.data['q'][0]=150
        self.send('jog',joint=0,delta=.5)
        self.assertAlmostEqual(self.c.data['q'][0],150.5)
        self.send('stop')
        for cmd in ('home','enable','jog','grip'):
            with self.assertRaises(Refused):self.send(cmd,confirm=True,delta=5)
        self.send('reset')
        self.assertFalse(self.c.stopped)

    def driver(self, profile, joints=((0,36000),(-62000,0),(26000,0)), width_um=48000):
        self.setUp()
        h=self.c.hw=Hardware()
        self.c.homed=False
        self.c.lock()
        cfg=create_agx_arm_config(robot=ArmModel.PIPER_X,firmeware_version=profile,
                                  interface='agx_cando',channel='0',bitrate=1000000)
        r=h.robot=AgxArmFactory.create_arm(cfg)
        h.tool=r.init_effector(r.OPTIONS.EFFECTOR.AGX_GRIPPER)
        self.tx=[]
        r._ctx.get_comm=Mock(return_value=Mock(send=self.tx.append))
        def feed(device,address,payload):
            device._parser.parse_packet(can.Message(timestamp=time.time(),
                arbitration_id=address,data=payload,is_extended_id=False))
        self.feed=feed
        feed(r,0x2a1,bytes(8))
        for i,values in enumerate(joints):
            feed(r,0x2a5+i,struct.pack('>ii',*values))
        for i in range(6):
            feed(r,0x261+i,bytes([0,240,0,25,25,64,0,0]))
        feed(h.tool,0x2a8,struct.pack('>ihBB',width_um,0,0,0))
        return r

    def test_real_sdk_offline(self):
        for profile in [PiperFW.DEFAULT,PiperFW.V183,PiperFW.V188,PiperFW.V189]:
            with self.subTest(profile=profile):
                r=self.driver(profile)
                data=self.c.refresh()
                self.assertFalse(data['fault'],data)
                self.assertFalse(data['homed'])
                self.assertEqual(data['enabled'],6)
                self.assertAlmostEqual(data['width'],48)
                with self.assertRaises(Refused):self.send('enable',confirm=True)
                with self.assertRaises(Refused):self.send('jog',joint=0,delta=1)
                self.assertFalse(self.tx)
                self.send('home',confirm=True)
                self.assertTrue(self.c.homing)
                self.assertFalse(self.c.unlocked)
                # Gripper is open (48mm), so Stage 0 closes gripper FIRST before any arm joint moves!
                self.assertEqual([p.arbitration_id for p in self.tx],[0x159])
                self.assertEqual(struct.unpack('>ihBB',self.tx[0].data),(0,500,1,0))
                self.feed(self.c.hw.tool,0x2a8,struct.pack('>ihBB',0,0,0,0))
                # Step through all planned safe waypoints until final zero pose
                data=self.c.refresh()
                while data['homing']:
                    _,target,spd=self.c.pending['waypoints'][self.c.pending['step']]
                    packets={p.arbitration_id:p.data for p in self.tx}
                    self.assertEqual(packets[0x151][2],spd)
                    for i in range(3):
                        vals=(round(target[2*i]*1000),round(target[2*i+1]*1000))
                        self.assertEqual(struct.unpack('>ii',packets[0x155+i]),vals)
                        self.feed(r,0x2a5+i,struct.pack('>ii',*vals))
                    data=self.c.refresh()
                self.assertTrue(data['homed'])
                self.assertFalse(data['homing'])
                self.assertTrue(data['unlocked'])
                self.assertEqual(data['stage'],'')
                self.tx.clear()
                self.c.next_move=0
                self.send('grip',delta=5)
                self.assertEqual(self.tx[-1].arbitration_id,0x159)
                self.assertEqual(struct.unpack('>ihBB',self.tx[-1].data),(5000,500,1,0))
                self.c.next_move=0
                self.send('jog',joint=0,delta=1)
                packets={p.arbitration_id:p.data for p in self.tx}
                self.assertEqual(packets[0x151][2],5)
                self.assertEqual(struct.unpack('>ii',packets[0x155]),(1000,0))
                self.assertEqual(struct.unpack('>ii',packets[0x156]),(0,0))
                self.assertEqual(struct.unpack('>ii',packets[0x157]),(0,0))
                self.c.next_move=0
                with self.assertRaises(Refused):self.send('jog',joint=1,delta=1)
                self.send('stop')
                self.assertEqual(self.tx[-1].arbitration_id,0x150)
                self.assertFalse(self.c.unlocked)
                with self.assertRaises(Refused):self.send('reset')

    def test_no_software_limit_and_stop_during_home(self):
        # Angles slightly past old LIMITS and negative resting gripper must not block read or home.
        r=self.driver(PiperFW.V189,joints=((0,-2500),(2700,-90200),(0,0)),width_um=-3300)
        data=self.c.refresh()
        self.assertEqual(data['fault'],'')
        self.assertAlmostEqual(data['width'],-3.3)
        self.send('home',confirm=True)
        self.assertTrue(self.c.homing)
        self.send('stop')
        self.assertFalse(self.c.homing)
        self.assertIsNone(self.c.pending)
        self.assertEqual(self.tx[-1].arbitration_id,0x150)

    def test_disconnect_auto_reset_and_direct(self):
        # Auto-reset disconnect: closes gripper first, runs staged safe waypoints at 10%, disables arm + gripper, closes CAN.
        r=self.driver(PiperFW.V189,joints=((30000,60000),(-50000,35000),(0,0)),width_um=30000)
        r.disconnect=Mock()
        self.send('disconnect',confirm=True,reset=True)
        self.assertTrue(self.c.disconnecting)
        self.assertIsNotNone(self.c.hw)
        # Stage 0 closes gripper first (no arm move yet)
        self.assertEqual([p.arbitration_id for p in self.tx],[0x159])
        self.assertEqual(struct.unpack('>ihBB',self.tx[0].data),(0,500,1,0))
        self.feed(self.c.hw.tool,0x2a8,struct.pack('>ihBB',0,0,0,0))
        orig_disable=r.disable
        def fake_disable():
            orig_disable()
            for i in range(6):
                self.feed(r,0x261+i,bytes([0,240,0,25,25,0,0,0]))
        r.disable=fake_disable
        data=self.c.refresh()
        visited=[]
        speeds=[]
        while data['real'] and data['disconnecting']:
            _,target,spd=self.c.pending['waypoints'][self.c.pending['step']]
            visited.append(target)
            speeds.append(spd)
            for i in range(3):
                vals=(round(target[2*i]*1000),round(target[2*i+1]*1000))
                self.feed(r,0x2a5+i,struct.pack('>ii',*vals))
            data=self.c.refresh()
        self.assertGreaterEqual(len(visited),4)
        # First arm waypoint must keep J1=30 while lifting/retracting before centering J1=0!
        self.assertAlmostEqual(visited[0][0],30.0)
        # Second-to-last reaches zero [0]*6 at 10%, final soft-lands J4 to 34° at 3% then MIT soft-releases BEFORE disable!
        self.assertEqual(visited[-2],[0.0]*6)
        self.assertEqual(visited[-1],[0.0,0.0,0.0,34.0,0.0,0.0])
        self.assertEqual(speeds[-1],3)
        self.assertFalse(data['real'])
        self.assertFalse(data['disconnecting'])
        self.assertIsNone(self.c.hw)
        # Post-disconnect simulated pose must preserve final soft-parked posture instead of jumping back to INITIAL!
        self.assertEqual(data['q'], [0.0, 0.0, 0.0, 34.0, 0.0, 0.0])
        self.assertAlmostEqual(data['width'], 0.0)
        r.disconnect.assert_called_once()
        tx_ids=[p.arbitration_id for p in self.tx]
        self.assertIn(0x15D,tx_ids)
        self.assertIn(0x471,tx_ids)
        self.assertLess(tx_ids.index(0x15D),tx_ids.index(0x471))

    def test_safe_home_planner_avoids_tabletop(self):
        cases=[
            [-80.0, 90.0, -40.0, 60.0, 0.0, 90.0],
            [30.0, 50.0, -10.0, 40.0, 0.0, 0.0],
            [0.0, 90.0, -80.0, 50.0, 0.0, 0.0],
            [144.8, 137.9, -5.0, 72.5, 59.3, -106.8],
            [-0.1, -2.4, 2.7, 35.4, 0.0, -7.3],
        ]
        for q in cases:
            with self.subTest(q=q):
                z0=fk_min_z(q)
                lwps,min_z=plan_safe_home(q)
                self.assertEqual(lwps[-1][1],[0.0]*6)
                self.assertGreaterEqual(min_z,min(z0-15.0,15.0))
                if abs(q[0])>15.0:
                    # Must not rotate J1 on the very first lift stage
                    self.assertAlmostEqual(lwps[0][1][0],q[0])
        # Direct disconnect (reset=False) works even after emergency stop without moving arm,
        # and preserves exact last real joint angles & gripper width in the 3D scene!
        r2=self.driver(PiperFW.V189,joints=((22000,48000),(-55000,12000),(-8000,15000)),width_um=31500)
        r2.disconnect=Mock()
        self.c.refresh()
        self.send('stop')
        with self.assertRaises(Refused):
            self.send('disconnect',confirm=True,reset=True)
        self.send('disconnect',confirm=True,reset=False)
        self.assertIsNone(self.c.hw)
        r2.disconnect.assert_called_once()
        st_after=self.c.refresh()
        self.assertEqual(st_after['q'],[22.0,48.0,-55.0,12.0,-8.0,15.0])
        self.assertAlmostEqual(st_after['width'],31.5)
        # Cold-start disabled arm with motion_status=1 (drifted under gravity) must allow home.
        r3=self.driver(PiperFW.V189,joints=((0,-2400),(2700,35400),(0,0)),width_um=400)
        for i in range(6):
            self.feed(r3,0x261+i,bytes([0,230,0,25,25,0,0,0]))
        self.feed(r3,0x2a1,bytes([1,0,1,0,1,0,0,0]))
        data=self.c.refresh()
        self.assertEqual(data['enabled'],0)
        self.assertFalse(data['moving'])
        orig_en=r3.enable
        def fake_enable():
            orig_en()
            for i in range(6):
                self.feed(r3,0x261+i,bytes([0,230,0,25,25,64,0,0]))
        r3.enable=fake_enable
        self.send('home',confirm=True)
        self.assertTrue(self.c.homing)
        # Firmware status 0x04 (TARGET_POS_EXCEEDS_LIMIT, err_code=0) allows one-click home recovery,
        # while blocking jog and while true faults (0x07 collision) still block home.
        r4=self.driver(PiperFW.V189,joints=((2189,-2526),(2660,35460),(0,-4537)),width_um=100)
        self.feed(r4,0x2a1,bytes([1,4,0,0,0,0,0,0]))
        d4=self.c.refresh()
        self.assertTrue(d4['recoverable'])
        self.assertIn('0x04',d4['fault'])
        with self.assertRaises(Refused):self.send('jog',joint=0,delta=1)
        self.send('home',confirm=True)
        self.assertTrue(self.c.homing)
        self.feed(r4,0x2a1,bytes([1,7,0,0,0,0,0,0]))
        d5=self.c.refresh()
        self.assertFalse(d5['recoverable'])
        self.assertFalse(self.c.homing)
        with self.assertRaises(Refused):self.send('home',confirm=True)

    def test_jog_gravity_droop_and_limit_clamp(self):
        # 1) Jogging J1 +1 deg while J4 has 0.3 deg gravity droop must settle cleanly without timeout.
        r=self.driver(PiperFW.V189,joints=((0,30000),(-30000,10000),(0,0)),width_um=0)
        self.c.homed=True
        self.send('enable',confirm=True)
        self.send('jog',joint=0,delta=1)
        self.assertIsNotNone(self.c.pending)
        # J1 arrives at 0.85 deg (0.15 error) while J4 droops 0.35 deg -> within realistic servo tolerance!
        self.feed(r,0x2a5,struct.pack('>ii',850,30000))
        self.feed(r,0x2a6,struct.pack('>ii',-30000,10350))
        d=self.c.refresh()
        self.assertFalse(d['waiting'])
        self.assertEqual(d['fault'],'')
        self.assertTrue(d['unlocked'])
        # 2) Jogging into a firmware limit (e.g. J2 -1 at 0 deg) with motors stationary must NOT latch timeout_fault!
        r2=self.driver(PiperFW.V189,joints=((0,0),(0,0),(0,0)),width_um=0)
        for i in range(6):
            self.feed(r2,0x251+i,struct.pack('>hhi',0,0,0))
        self.c.homed=True
        self.send('enable',confirm=True)
        self.send('jog',joint=1,delta=-1)
        # Firmware clamps J2 at 0 deg and keeps motion_status=1 while motor velocity is 0.
        self.feed(r2,0x2a1,bytes([1,0,1,0,1,0,0,0]))
        self.c.pending['started']-=1.0
        self.c.hw._still_since=time.monotonic()-1.0
        self.c.refresh()
        self.c.pending['still_since']-=0.5
        d2=self.c.refresh()
        self.assertFalse(d2['waiting'])
        self.assertFalse(d2['moving'])
        self.assertEqual(d2['fault'],'')
        self.assertTrue(d2['unlocked'])
        self.assertIn('J2',d2['notice'])

    def test_stale_pair_and_fault(self):
        r=self.driver(PiperFW.V189)
        self.c.homed=True
        self.send('enable',confirm=True)
        r._parser.joint_12.timestamp-=2
        with self.assertRaises(Refused):self.send('jog',joint=1,delta=1)
        self.assertFalse(self.c.unlocked)
        r._parser.joint_12.timestamp=time.time()
        r._parser.parse_packet(can.Message(timestamp=time.time(),arbitration_id=0x2a1,
                                            data=bytes([1,7,0,0,0,0,0,0])))
        with self.assertRaises(Refused):self.send('enable',confirm=True)
        self.assertFalse(self.tx)

    def test_firmware_startup_and_retry(self):
        # Use the vendor parser, request encoding and response validation. No USB I/O.
        for profile in (PiperFW.DEFAULT, PiperFW.V189):
            with self.subTest(profile=profile):
                r=self.driver(profile)
                reply=bytearray(88)
                reply[:8]=b'H-V1.2-1'
                reply[60:68]=b'S-V1.8-9'
                def respond(frame):
                    self.tx.append(frame)
                    self.assertEqual(frame.arbitration_id,0x4af)
                    size = 16 if len(self.tx)==2 else len(reply)
                    for n in range(0,size,8):
                        r._arm_ctx.parse_packet(can.Message(timestamp=time.time(),
                            arbitration_id=0x4af,data=reply[n:n+8]))
                r._ctx.get_comm.return_value.send=respond
                self.assertEqual(r.get_fps(),0)
                # Old behaviour: all eleven reply frames dropped before FPS is ready.
                self.assertIsNone(r.get_firmware(timeout=.01))
                r._ctx._req_stamp.clear()
                end=threading.Event()
                def start_stats():
                    r._ctx.fps.start()
                    while not end.wait(.015):
                        r._arm_ctx.parse_packet(can.Message(timestamp=time.time(),
                            arbitration_id=0x2a1,data=bytes(8)))
                timer=threading.Timer(.08,start_stats)
                timer.start()
                try:
                    # Second request returns only two segments, the retry all eleven.
                    self.assertEqual(self.c.hw._query_version(),'S-V1.8-9')
                    self.assertEqual(len(self.tx),3)
                finally:
                    end.set()
                    timer.join()
                    r._ctx.fps.stop()

    def test_diagnostic_no_frames_and_no_firmware(self):
        r=self.driver(PiperFW.DEFAULT)
        for k in ['joint_12','joint_34','joint_56']:
            getattr(r._parser,k).timestamp=0
        r.get_arm_status().timestamp=0
        with patch('hardware.arm_driver.time.monotonic',side_effect=[0,2]):
            with self.assertRaisesRegex(Refused,'关节反馈 0/6.*状态帧缺失'):
                self.c.hw._query_version()
        self.assertFalse(self.tx)
        r=self.driver(PiperFW.DEFAULT)
        with patch.object(r,'get_fps',return_value=100), patch.object(r,'get_firmware',return_value=None) as query:
            with self.assertRaisesRegex(Refused,'关节反馈 6/6.*两次查询'):
                self.c.hw._query_version()
            self.assertEqual(query.call_count,2)

    def test_probe_failure_cannot_unlock_hardware(self):
        for answers in [[Refused('未收到反馈')],['S-V1.8-9','S-V1.8-8'],['unknown']]:
            robot=Mock()
            with patch('hardware.arm_driver.sys.platform','win32'), patch('can.detect_available_configs',return_value=[{}]), \
                 patch.object(AgxArmFactory,'create_arm',return_value=robot), \
                 patch.object(Hardware,'_query_version',side_effect=answers):
                with self.assertRaises(Refused):
                    self.send('connect',confirm=True)
            self.assertIsNone(self.c.hw)
            robot.disconnect.assert_called()
            robot.enable.assert_not_called()
            robot.move_j.assert_not_called()
            robot.init_effector.return_value.move_gripper_m.assert_not_called()

    def test_demos_geometry_and_chicken_head_pin(self):
        wave = build_wave_demo(15)
        self.assertGreaterEqual(len(wave), 6)
        for label, q, width, spd in wave:
            self.assertEqual(spd, 15)
            self.assertGreaterEqual(fk_min_z(q), 300.0, label)

        chicken = build_chicken_head_demo(15)
        self.assertGreaterEqual(len(chicken), 25)
        T0 = _fk_T(CHICKEN_CENTER)
        tip0 = [T0[i][3] + T0[i][2] * GRIPPER_TIP_LEN for i in range(3)]
        mins = [999.0] * 6
        maxs = [-999.0] * 6
        for label, q, width, spd in chicken:
            self.assertGreaterEqual(fk_min_z(q), 300.0, label)
            T = _fk_T(q)
            tip = [T[i][3] + T[i][2] * GRIPPER_TIP_LEN for i in range(3)]
            err_mm = math.hypot(*(tip[i] - tip0[i] for i in range(3))) * 1000.0
            self.assertLess(err_mm, 0.5, f'{label}: tip drift {err_mm:.3f} mm')
            for j in range(6):
                mins[j] = min(mins[j], q[j])
                maxs[j] = max(maxs[j], q[j])
        # All 6 joints actively coordinate to keep the fingertip pinned while re-orienting
        for j in range(6):
            self.assertGreater(maxs[j] - mins[j], 5.0, f'J{j+1} barely moved')

    def test_sim_demos_bookmarks_and_cancel(self):
        # 1) Wave demo in Simulation Mode runs step-by-step and completes cleanly
        self.send('demo', name='wave', speed=20)
        st = self.c.refresh()
        self.assertTrue(st['playing'])
        self.assertIn('/', st['stage'])
        for _ in range(300):
            if not st['playing']:
                break
            self.c.pending['sim_ts'] -= 0.25
            st = self.c.refresh()
        self.assertFalse(st['playing'])
        self.assertIn('挥手打招呼', st['notice'])
        # 2) Chicken-head demo can be cancelled mid-flight cleanly
        self.send('demo', name='chicken_head', speed=15)
        st = self.c.refresh()
        self.assertTrue(st['playing'])
        self.c.pending['sim_ts'] -= 0.2
        st = self.c.refresh()
        self.send('cancel')
        st = self.c.refresh()
        self.assertFalse(st['playing'])
        self.assertIsNone(self.c.pending)
        self.assertEqual(st['fault'], '')
        # 3) Custom bookmark play sequence moves both joints and gripper
        steps = [
            dict(name='左看', q=[20.0, 50.0, -65.0, -5.0, 0.0, 0.0], width=70.0),
            dict(name='右看', q=[-20.0, 50.0, -65.0, -5.0, 0.0, 0.0], width=15.0),
        ]
        self.send('play', steps=steps, title='书签测试', speed=20)
        st = self.c.refresh()
        self.assertTrue(st['playing'])
        for _ in range(200):
            if not st['playing']:
                break
            self.c.pending['sim_ts'] -= 0.25
            st = self.c.refresh()
        self.assertFalse(st['playing'])
        self.assertAlmostEqual(st['q'][0], -20.0, places=1)
        self.assertAlmostEqual(st['width'], 15.0, places=0)
        self.assertIn('书签测试', st['notice'])
        # 4) Validation guards
        with self.assertRaises(Refused):
            self.send('demo', name='unknown', speed=15)
        with self.assertRaises(Refused):
            self.send('demo', name='wave', speed=40)
        with self.assertRaises(Refused):
            self.send('play', steps=[], speed=15)

    def test_real_demos_bookmarks_safety_and_cancel(self):
        r = self.driver(PiperFW.V189, joints=((0, 0), (0, 0), (0, 0)), width_um=0)
        # Before homing, demo and play are blocked
        with self.assertRaises(Refused):
            self.send('demo', name='wave', speed=15, confirm=True)
        with self.assertRaises(Refused):
            self.send('play', steps=[dict(name='A', q=[0, 50, -60, 0, 0, 0])], confirm=True)
        self.c.homed = True
        self.send('enable', confirm=True)
        # Missing confirmation is refused on real hardware
        with self.assertRaises(Refused):
            self.send('demo', name='wave', speed=15)
        # Tabletop-scraping bookmark pose is intercepted BEFORE sending any CAN frame
        self.tx.clear()
        low_pose = [0.0, 145.0, 0.0, 40.0, 0.0, 0.0]
        self.assertLess(fk_min_z(low_pose), 20.0)
        with self.assertRaisesRegex(Refused, '刮擦桌面'):
            self.send('play', steps=[dict(name='过低姿态', q=low_pose)], speed=15, confirm=True)
        self.assertFalse(self.tx)
        # Wave demo executes safely on real hardware with speed + gripper commands
        self.send('demo', name='wave', speed=15, confirm=True)
        data = self.c.refresh()
        self.assertTrue(data['playing'])
        while data['playing']:
            _, target, spd = self.c.pending['waypoints'][self.c.pending['step']]
            self.assertEqual(spd, 15)
            for i in range(3):
                vals = (round(target[2 * i] * 1000), round(target[2 * i + 1] * 1000))
                self.feed(r, 0x2a5 + i, struct.pack('>ii', *vals))
            data = self.c.refresh()
        self.assertTrue(data['unlocked'])
        self.assertIn('挥手打招呼', data['notice'])
        self.assertIn(0x159, [p.arbitration_id for p in self.tx])
        # Chicken-head demo can be cancelled mid-way and holds current pose at 5% speed
        self.tx.clear()
        self.send('demo', name='chicken_head', speed=15, confirm=True)
        data = self.c.refresh()
        self.assertTrue(data['playing'])
        self.tx.clear()
        self.send('cancel')
        data = self.c.refresh()
        self.assertFalse(data['playing'])
        self.assertTrue(data['unlocked'])
        packets = {p.arbitration_id: p.data for p in self.tx}
        self.assertEqual(packets[0x151][2], 5)
        self.assertIn(0x155, packets)

    def test_origin_and_replay(self):
        with Station() as server:
            t=threading.Thread(target=server.serve_forever,daemon=True)
            t.start()
            try:
                for origin,session in [('https://example.com',server.secret),(server.origin,'bad')]:
                    req=Request(server.origin+'/api',b'{"action":"stop"}',
                                headers={'Origin':origin,'X-Session':session})
                    with self.assertRaises(HTTPError) as exc:urlopen(req)
                    self.assertEqual(exc.exception.code,403)
                s=server.dispatch(dict(action='state'))
                cmd=dict(action='grip',delta=5,rev=s['rev'],ticket=s['ticket'])
                server.dispatch(cmd)
                with self.assertRaises(Refused):server.dispatch(cmd)
                self.assertEqual(server.controller.data['width'],53)
                # cancel works without needing a fresh ticket
                s2=server.dispatch(dict(action='state'))
                server.dispatch(dict(action='demo',name='wave',speed=15,rev=s2['rev'],ticket=s2['ticket']))
                s3=server.dispatch(dict(action='cancel'))
                self.assertFalse(s3['playing'])
            finally:server.shutdown();t.join()

    def test_depth_measure_and_bmp(self):
        # 1) 10x10 depth buffer with scale=0.5 mm/unit; center (5, 4) surrounded by holes (0), noise spike, and ~1000 raw (500 mm)
        w, h, scale = 10, 10, 0.5
        buf = bytearray(w * h * 2)
        for y in range(2, 7):
            for x in range(3, 8):
                struct.pack_into('<H', buf, (y * w + x) * 2, 1000)
        # Insert 0-holes and a wild outlier spike (19000 -> 9500 mm) inside the 5x5 neighborhood
        struct.pack_into('<H', buf, (4 * w + 5) * 2, 0)
        struct.pack_into('<H', buf, (3 * w + 4) * 2, 19000)
        # Intrinsics defined at 20x20 (2x resolution) to verify proportional rescaling
        intr = dict(fx=100.0, fy=100.0, cx=10.0, cy=10.0, width=20, height=20)
        m = measure_depth_point(bytes(buf), w, h, scale, intr, 5, 4, radius=2, aligned=True)
        self.assertTrue(m['valid'])
        self.assertEqual(m['u'], 5)
        self.assertEqual(m['v'], 4)
        self.assertAlmostEqual(m['depth_mm'], 500.0)
        # Scaled intrinsics: fx=fy=50, cx=cy=5 -> x=(5-5)*500/50=0, y=(4-5)*500/50=-10
        self.assertAlmostEqual(m['x_mm'], 0.0)
        self.assertAlmostEqual(m['y_mm'], -10.0)
        self.assertTrue(m['aligned'])
        # Empty corner has only zeros -> invalid measurement
        miss = measure_depth_point(bytes(buf), w, h, scale, intr, 0, 0, radius=1)
        self.assertFalse(miss['valid'])
        self.assertIn('无有效深度', miss['reason'])
        # 2) BMP encoder creates valid 24-bit top-down BMP header with 4-byte padded rows (width=3 -> row=12 bytes)
        rgb = bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 10, 20, 30, 40, 50, 60, 70, 80, 90])
        bmp = encode_rgb_bmp(rgb, 3, 2)
        self.assertEqual(bmp[:2], b'BM')
        file_sz, _, _, off = struct.unpack_from('<IHHI', bmp, 2)
        self.assertEqual(file_sz, len(bmp))
        self.assertEqual(off, 54)
        self.assertEqual(len(bmp), 54 + 12 * 2)
        bi_w, bi_h, planes, bpp = struct.unpack_from('<iiHH', bmp, 18)
        self.assertEqual((bi_w, bi_h, planes, bpp), (3, -2, 1, 24))
        # First pixel RGB(255,0,0) stored as BGR(0,0,255)
        self.assertEqual(bmp[54:57], bytes([0, 0, 255]))

    def test_depth_endpoints_and_security(self):
        with Station() as server:
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                fake_depth = bytearray(4 * 4 * 2)
                for i in range(16):
                    struct.pack_into('<H', fake_depth, i * 2, 600)
                fake_intr = dict(fx=500.0, fy=500.0, cx=2.0, cy=2.0, width=4, height=4)
                server.depth.status = Mock(return_value=dict(available=True, running=True, align='sw', devices=[]))
                server.depth.start = Mock(return_value=dict(available=True, running=True, align='sw', device=dict(name='Dabai DC1')))
                server.depth.stop = Mock()
                server.depth.get_color = Mock(return_value=(b'\xff\xd8\xff\xd9', 'image/jpeg', 4, 4, 7))
                server.depth.get_depth = Mock(return_value=(bytes(fake_depth), 4, 4, 1.0, True, fake_intr, 7))

                # Unauthenticated GET /depth/* must be rejected with 403
                for ep in ('/depth/color', '/depth/map'):
                    req = Request(server.origin + ep, headers={'X-Session': 'wrong'})
                    with self.assertRaises(HTTPError) as exc:
                        urlopen(req)
                    self.assertEqual(exc.exception.code, 403)

                # Authenticated GET /depth/color & /depth/map return binary data and metadata headers
                req_c = Request(server.origin + '/depth/color', headers={'X-Session': server.secret})
                with urlopen(req_c) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(resp.headers.get('Content-Type'), 'image/jpeg')
                    self.assertEqual(resp.headers.get('X-Frame-Id'), '7')
                    self.assertEqual(resp.read(), b'\xff\xd8\xff\xd9')

                req_d = Request(server.origin + '/depth/map', headers={'X-Session': server.secret})
                with urlopen(req_d) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(resp.headers.get('X-Width'), '4')
                    self.assertEqual(resp.headers.get('X-Height'), '4')
                    self.assertEqual(resp.headers.get('X-Depth-Scale'), '1.000000')
                    self.assertEqual(resp.headers.get('X-Aligned'), '1')
                    self.assertEqual(resp.headers.get('X-Fx'), '500.0000')
                    self.assertEqual(resp.read(), bytes(fake_depth))

                # Depth API actions work without consuming or invalidating arm tickets
                arm_state = server.dispatch(dict(action='state'))
                st = server.dispatch(dict(action='depth_start', align='sw'))
                server.depth.start.assert_called_with(align='sw', enable_color=True, enable_depth=True, enable_ir=True)
                self.assertEqual(st['device']['name'], 'Dabai DC1')
                server.dispatch(dict(action='depth_start', align='hw', enable_color=True, enable_depth=True, enable_ir=False))
                server.depth.start.assert_called_with(align='hw', enable_color=True, enable_depth=True, enable_ir=False)
                with self.assertRaises(DepthError):
                    DepthCamera().start(enable_color=False, enable_depth=False, enable_ir=False)
                self.assertEqual(server.dispatch(dict(action='depth_status'))['running'], True)
                meas = server.dispatch(dict(action='depth_measure', u=2, v=2, radius=1))
                self.assertTrue(meas['valid'])
                self.assertAlmostEqual(meas['depth_mm'], 600.0)
                server.dispatch(dict(action='depth_stop'))
                server.depth.stop.assert_called_once()
                # Existing arm ticket must still work!
                after = server.dispatch(dict(action='grip', delta=5, rev=arm_state['rev'], ticket=arm_state['ticket']))
                self.assertEqual(after['width'], 53)
                # DepthError maps to Refused and must NOT lock the arm controller
                server.depth.start.side_effect = DepthError('camera disconnected')
                with self.assertRaises(Refused):
                    server.dispatch(dict(action='depth_start', align='sw'))
                self.assertTrue(server.controller.unlocked)
            finally:
                server.shutdown()
                t.join()

    def test_move_joint_and_wait_for_arrival(self):
        # Real mock hardware: slider/numeric move enforces limits, tabletop clearance, and wait-for-arrival!
        r = self.driver(PiperFW.V189, joints=((0, 45000), (-55000, 0), (0, 0)), width_um=0)
        self.c.homed = True
        self.send('enable', confirm=True)
        # Out-of-limit rejected
        with self.assertRaises(Refused):
            self.send('move_joint', joint=0, target=160.0, speed=10)
        # Tabletop-scraping target (lowering J2 from elevated 45 deg down to 120 deg) rejected before sending CAN
        self.tx.clear()
        self.feed(r, 0x2a5, struct.pack('>ii', 0, 45000))
        self.feed(r, 0x2a6, struct.pack('>ii', -5000, 40000))
        self.c.refresh()
        with self.assertRaisesRegex(Refused, '刮擦桌面'):
            self.send('move_joint', joint=1, target=120.0, speed=10)
        self.assertFalse(self.tx)
        # Restore safe elevated pose for arrival lock test
        self.feed(r, 0x2a5, struct.pack('>ii', 0, 45000))
        self.feed(r, 0x2a6, struct.pack('>ii', -55000, 0))
        self.c.refresh()
        # Valid move starts and locks out subsequent move until arrival!
        self.send('move_joint', joint=0, target=25.0, speed=10)
        st = self.c.refresh()
        self.assertTrue(st['waiting'])
        self.assertIn('J1', st['stage'])
        with self.assertRaises(Refused):
            self.send('move_joint', joint=0, target=-10.0, speed=10)
        with self.assertRaises(Refused):
            self.send('jog', joint=0, delta=1)
        # Simulate joint reaching target 25 deg
        self.feed(r, 0x2a5, struct.pack('>ii', 25000, 45000))
        st2 = self.c.refresh()
        self.assertFalse(st2['waiting'])
        self.assertTrue(st2['unlocked'])
        # Next move now accepted cleanly
        self.c.next_move = 0
        self.send('move_joint', joint=0, target=10.0, speed=15)
        self.assertTrue(self.c.refresh()['waiting'])

    def test_set_gripper_and_model_detection(self):
        # Simulation gripper target & model switching
        self.send('set_gripper', width=72.5)
        self.assertAlmostEqual(self.c.refresh()['width'], 72.5)
        det = detect_arm_hardware(None, 'piper_x')
        self.assertIn('profiles', det)
        self.assertIn('nero', det['profiles'])
        self.send('set_model', model='nero')
        st = self.c.refresh()
        self.assertEqual(st['model'], 'nero')
        self.assertEqual(st['dof'], 7)
        self.assertEqual(len(st['q']), 7)
        self.assertEqual(len(st['limits']), 7)
        # Cannot switch model while real hardware is connected
        self.driver(PiperFW.V189)
        self.c.hw.fw_info = {'node_type': 'Piper_', 'software_version': 'S-V1.9-1', 'hardware_version': 'H-V1.2-1'}
        with self.assertRaises(Refused):
            self.send('set_model', model='piper')
        det_live = detect_arm_hardware(self.c.hw, 'piper_x')
        self.assertTrue(det_live['connected'])
        self.assertEqual(det_live['fw_info']['hardware_version'], 'H-V1.2-1')

    def test_all_five_demos_safe_geometry(self):
        self.assertEqual(len(DEMO_CATALOG), 5)
        for item in DEMO_CATALOG:
            with self.subTest(demo=item['id']):
                title, steps = build_demo(item['id'], 15)
                self.assertTrue(title and steps)
                prev = steps[0][1]
                for label, q, width, spd in steps:
                    self.assertEqual(len(q), 6)
                    for v, (lo, hi) in zip(q, ARM_PROFILES['piper_x']['limits']):
                        self.assertGreaterEqual(v, lo, f'{item["id"]}/{label}: {v} < {lo}')
                        self.assertLessEqual(v, hi, f'{item["id"]}/{label}: {v} > {hi}')
                    mz, _ = _seg_min_z(prev, q)
                    self.assertGreaterEqual(mz, 240.0, f'{item["id"]}/{label}: min_Z={mz:.1f} mm')
                    prev = q

    def test_depth_ir_endpoint(self):
        with Station() as server:
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                fake_ir = bytes(range(256))[:32]
                server.depth.get_ir = Mock(return_value=(fake_ir, 4, 4, 10, 'Y10', 9))
                # Unauthenticated rejected
                with self.assertRaises(HTTPError) as exc:
                    urlopen(Request(server.origin + '/depth/ir', headers={'X-Session': 'bad'}))
                self.assertEqual(exc.exception.code, 403)
                # Authenticated returns IR buffer & metadata headers
                with urlopen(Request(server.origin + '/depth/ir', headers={'X-Session': server.secret})) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(resp.headers.get('X-Width'), '4')
                    self.assertEqual(resp.headers.get('X-Height'), '4')
                    self.assertEqual(resp.headers.get('X-Bit-Depth'), '10')
                    self.assertEqual(resp.headers.get('X-Format'), 'Y10')
                    self.assertEqual(resp.headers.get('X-Frame-Id'), '9')
                    self.assertEqual(resp.read(), fake_ir)
                # detect_arm utility endpoint works without consuming arm ticket
                arm_state = server.dispatch(dict(action='state'))
                det = server.dispatch(dict(action='detect_arm'))
                self.assertIn('profiles', det)
                after = server.dispatch(dict(action='grip', delta=5, rev=arm_state['rev'], ticket=arm_state['ticket']))
                self.assertEqual(after['width'], 53)
            finally:
                server.shutdown()
                t.join()

    def test_terminal_safe_shutdown_parks_and_blocks_new_cmds(self):
        with Station() as server:
            r = self.driver(PiperFW.V189, joints=((30000, 60000), (-50000, 35000), (0, 0)), width_um=0)
            r.disconnect = Mock()
            server.controller = self.c
            server.depth.stop = Mock()
            server.depth.status = Mock(return_value={'running': True})

            def fake_disable():
                for i in range(6):
                    self.feed(r, 0x261 + i, bytes([0, 240, 0, 25, 25, 0, 0, 0]))
            r.disable = fake_disable

            logs = []
            # Background driver simulator feeds requested waypoints until safe_shutdown finishes parking
            done = threading.Event()
            result = []

            def run_shutdown():
                res = server.safe_shutdown(park=True, on_status=logs.append, timeout=5.0, tick_http=False)
                result.append(res)
                done.set()

            th = threading.Thread(target=run_shutdown, daemon=True)
            th.start()
            t0 = time.monotonic()
            while not done.is_set() and time.monotonic() - t0 < 4.0:
                with server.gate:
                    pending = self.c.pending
                    if pending and pending.get('mode') == 'disconnect':
                        # While shutting down, jog must be refused while state & stop remain allowed
                        with self.assertRaises(Refused):
                            server.dispatch(dict(action='jog', joint=0, delta=1))
                        self.assertIn('disconnecting', server.dispatch(dict(action='state')))
                        _, target, _ = pending['waypoints'][pending['step']]
                        for i in range(3):
                            vals = (round(target[2 * i] * 1000), round(target[2 * i + 1] * 1000))
                            self.feed(r, 0x2a5 + i, struct.pack('>ii', *vals))
                time.sleep(0.03)
            th.join(timeout=2.0)
            self.assertEqual(result, ['parked'])
            self.assertIsNone(server.controller.hw)
            server.depth.stop.assert_called_once()
            r.disconnect.assert_called_once()
            self.assertTrue(any('安全归零' in m for m in logs))

    def test_terminal_safe_shutdown_abort_direct_and_fault(self):
        # 1) Abort event mid-park triggers electronic E-stop (0x150) and closes CAN
        with Station() as server:
            r = self.driver(PiperFW.V189, joints=((30000, 60000), (-50000, 35000), (0, 0)), width_um=0)
            r.disconnect = Mock()
            server.controller = self.c
            server.depth.stop = Mock()
            abort = threading.Event()
            abort.set()
            res = server.safe_shutdown(park=True, on_status=lambda *_: None, abort_event=abort, timeout=3.0)
            self.assertEqual(res, 'aborted')
            self.assertIsNone(server.controller.hw)
            self.assertIn(0x150, [p.arbitration_id for p in self.tx])
            server.depth.stop.assert_called_once()
            r.disconnect.assert_called_once()

        # 2) Direct mode closes CAN & camera without sending any motion frames
        with Station() as server:
            r = self.driver(PiperFW.V189, joints=((30000, 60000), (-50000, 35000), (0, 0)), width_um=0)
            r.disconnect = Mock()
            server.controller = self.c
            server.depth.stop = Mock()
            res = server.safe_shutdown(park=False, on_status=lambda *_: None)
            self.assertEqual(res, 'direct_closed')
            self.assertIsNone(server.controller.hw)
            self.assertFalse(self.tx)
            server.depth.stop.assert_called_once()
            r.disconnect.assert_called_once()

        # 3) Faulted arm skips auto-move and closes CAN cleanly
        with Station() as server:
            r = self.driver(PiperFW.V189)
            self.feed(r, 0x2a1, bytes([1, 7, 0, 0, 0, 0, 0, 0]))
            r.disconnect = Mock()
            server.controller = self.c
            server.depth.stop = Mock()
            res = server.safe_shutdown(park=True, on_status=lambda *_: None)
            self.assertEqual(res, 'fault_closed')
            self.assertIsNone(server.controller.hw)
            self.assertFalse(self.tx)
            server.depth.stop.assert_called_once()
            r.disconnect.assert_called_once()

    def test_mesh_static_serving_and_traversal_guard(self):
        parts = (
            'base_link', 'link1', 'link2', 'link3', 'link4', 'link5',
            'link6', 'flange', 'gripper_base', 'gripper_link1', 'gripper_link2',
        )
        with Station() as server:
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                for name in parts:
                    url = f'{server.origin}/meshes/piper_x/{name}.bin'
                    with urlopen(url) as resp:
                        self.assertEqual(resp.status, 200)
                        self.assertEqual(resp.headers.get('Content-Type'), 'application/octet-stream')
                        data = resp.read()
                    self.assertGreaterEqual(len(data), 16, name)
                    magic, v_count, i_count, flags = struct.unpack_from('<4sIII', data, 0)
                    self.assertEqual(magic, b'PMH1', name)
                    self.assertGreater(v_count, 0, name)
                    self.assertGreater(i_count, 0, name)
                    nrm_pad = (4 - ((v_count * 3) % 4)) % 4
                    col_pad = (4 - ((v_count * 3) % 4)) % 4
                    idx_stride = 4 if (flags & 1) else 2
                    expected_len = 16 + v_count * 12 + (v_count * 3 + nrm_pad) + (v_count * 3 + col_pad) + i_count * idx_stride
                    self.assertEqual(len(data), expected_len, name)

                for bad_path in (
                    '/meshes/../ui.js',
                    '/meshes/piper_x/../../arm.py',
                    '/meshes/agx_arm_urdf.LICENSE',
                    '/meshes/piper_x/nonexistent.bin',
                ):
                    with self.assertRaises(HTTPError, msg=bad_path) as exc:
                        urlopen(server.origin + bad_path)
                    self.assertEqual(exc.exception.code, 404, bad_path)
            finally:
                server.shutdown()
                t.join()

    def test_depth_fps_decays_when_stale(self):
        cam = DepthCamera()
        cam._running = True
        cam._fps = 15.0
        cam._last_frame_ts = time.monotonic() - 0.5
        self.assertEqual(cam.status(scan=False)['fps'], 15.0)
        cam._last_frame_ts = time.monotonic() - 3.0
        self.assertEqual(cam.status(scan=False)['fps'], 0.0)

    def test_cartesian_ik_preview_and_move_safety(self):
        # 1) Round-trip FK -> IK -> FK for both TCP and flange frames
        base_q = [0.0, 50.0, -68.0, 10.0, 0.0, 0.0]
        for ref in ('tcp', 'flange'):
            with self.subTest(ref=ref):
                tip_len = GRIPPER_TIP_LEN if ref == 'tcp' else 0.0
                pose0 = fk_tcp_pose_mm_deg(base_q, tip_len=tip_len)
                res = solve_pose_ik(base_q, delta=[20.0, -15.0, 25.0, 0.0, 0.0, 0.0], ref=ref)
                self.assertTrue(res['ok'], res)
                self.assertLess(res['pos_err_mm'], 0.5)
                self.assertLess(res['rot_err_deg'], 0.5)
                pose1 = res['pose']
                self.assertAlmostEqual(pose1[0], pose0[0] + 20.0, delta=0.8)
                self.assertAlmostEqual(pose1[1], pose0[1] - 15.0, delta=0.8)
                self.assertAlmostEqual(pose1[2], pose0[2] + 25.0, delta=0.8)
                # Direct target back to pose0
                back = solve_pose_ik(res['q'], target_pose=pose0, ref=ref)
                self.assertTrue(back['ok'], back)
                self.assertLess(back['pos_err_mm'], 0.5)

        # 2) Unreachable target rejected
        bad = solve_pose_ik(base_q, target_pose=[900.0, 0.0, 200.0, 0.0, 90.0, 0.0], ref='tcp')
        self.assertFalse(bad['ok'])
        self.assertIn('超出可达', bad['error'])

        # 3) Station preview_pose works without consuming arm ticket
        with Station() as server:
            st = server.dispatch(dict(action='state'))
            pv = server.dispatch(dict(action='preview_pose', delta=[0.0, 0.0, 30.0, 0.0, 0.0, 0.0], ref='tcp'))
            self.assertTrue(pv['ok'], pv)
            self.assertIn('min_z_mm', pv)
            # Ticket from state must remain valid
            server.dispatch(dict(action='grip', delta=5, rev=st['rev'], ticket=st['ticket']))
            # Extremely low Z target flagged unsafe or unreachable
            pv_low = server.dispatch(dict(action='preview_pose', delta=[0.0, 0.0, -350.0, 0.0, 0.0, 0.0], ref='tcp'))
            self.assertFalse(pv_low['ok'])

        # 4) Simulation move_cartesian animates and completes cleanly
        self.c.data['q'] = list(base_q)
        self.send('move_cartesian', delta=[0.0, 0.0, 25.0, 0.0, 0.0, 0.0], ref='tcp', speed=15)
        st = self.c.refresh()
        self.assertTrue(st['waiting'])
        for _ in range(120):
            if not st['waiting']:
                break
            self.c.pending['sim_ts'] -= 0.25
            st = self.c.refresh()
        self.assertFalse(st['waiting'])

        # 5) Real mock hardware cart_move verifies arrival & blocks unsafe/unreachable targets before TX
        r = self.driver(PiperFW.V189, joints=((0, 50000), (-68000, 10000), (0, 0)), width_um=0)
        self.c.homed = True
        self.send('enable', confirm=True)
        self.tx.clear()
        with self.assertRaises(Refused):
            self.send('move_cartesian', target=[900.0, 0.0, 200.0, 0.0, 90.0, 0.0], ref='tcp', speed=10)
        self.assertFalse(self.tx)
        self.send('move_cartesian', delta=[0.0, 0.0, 25.0, 0.0, 0.0, 0.0], ref='tcp', speed=10)
        st = self.c.refresh()
        self.assertTrue(st['waiting'])
        self.assertTrue(any(p.arbitration_id == 0x155 for p in self.tx))
        _, target, _ = self.c.pending['waypoints'][0]
        for i in range(3):
            vals = (round(target[2 * i] * 1000), round(target[2 * i + 1] * 1000))
            self.feed(r, 0x2a5 + i, struct.pack('>ii', *vals))
        st_done = self.c.refresh()
        self.assertFalse(st_done['waiting'])
        self.assertTrue(st_done['unlocked'])

    def test_play_per_step_speed_dwell_and_loops(self):
        # 1) Simulation: 2 loops with per-step speed and dwell
        steps = [
            dict(name='A', q=[10.0, 50.0, -68.0, 10.0, 0.0, 0.0], width=60.0, speed=20, dwell=0.4),
            dict(name='B', q=[-10.0, 50.0, -68.0, 10.0, 0.0, 0.0], width=10.0, speed=10, dwell=0.2),
        ]
        self.send('play', steps=steps, title='循环抓取', speed=15, loops=2)
        st = self.c.refresh()
        self.assertTrue(st['playing'])
        self.assertIn('第1/2轮', st['stage'])
        saw_dwell = False
        saw_loop2 = False
        for _ in range(350):
            if not st['playing']:
                break
            if '停顿' in st['stage']:
                saw_dwell = True
                self.c.pending['dwell_until'] -= 0.5
            elif self.c.pending:
                self.c.pending['sim_ts'] -= 0.25
            if '第2/2轮' in st['stage']:
                saw_loop2 = True
            st = self.c.refresh()
        self.assertFalse(st['playing'])
        self.assertTrue(saw_dwell)
        self.assertTrue(saw_loop2)
        self.assertIn('循环抓取', st['notice'])

        # 2) Mock real hardware: verifies per-step speed on CAN 0x151 and dwell wait
        r = self.driver(PiperFW.V189, joints=((0, 50000), (-68000, 10000), (0, 0)), width_um=0)
        self.c.homed = True
        self.send('enable', confirm=True)
        self.tx.clear()
        self.send('play', steps=steps, title='真机循环', speed=15, loops=2, confirm=True)
        seen_speeds = []
        data = self.c.refresh()
        for _ in range(40):
            if not data['playing']:
                break
            if self.c.pending['phase'] == 'dwell':
                self.c.pending['dwell_until'] -= 1.0
                data = self.c.refresh()
                continue
            _, target, spd = self.c.pending['waypoints'][self.c.pending['step']]
            seen_speeds.append(spd)
            for i in range(3):
                vals = (round(target[2 * i] * 1000), round(target[2 * i + 1] * 1000))
                self.feed(r, 0x2a5 + i, struct.pack('>ii', *vals))
            data = self.c.refresh()
        self.assertFalse(data['playing'])
        self.assertEqual(seen_speeds, [20, 10, 20, 10])
        tx_speeds = [p.data[2] for p in self.tx if p.arbitration_id == 0x151]
        dedup_speeds = [v for i, v in enumerate(tx_speeds) if i == 0 or v != tx_speeds[i - 1]]
        self.assertEqual(dedup_speeds, [20, 10, 20, 10])

        # 3) Proactive driver thermal warning surfaces in refresh()
        self.feed(r, 0x261, bytes([0, 200, 0, 68, 63, 64, 0, 0]))
        warn_st = self.c.refresh()
        self.assertTrue(any('电机温度' in w for w in warn_st['driver_warnings']), warn_st['driver_warnings'])
        self.assertTrue(any('驱动温度' in w for w in warn_st['driver_warnings']), warn_st['driver_warnings'])

    def test_hand_eye_transform_touch_calibration_and_vision_plan(self):
        import tempfile
        import hand_eye as he

        # 1) Zero-pose Camera->Base transform places a point 300 mm ahead in front of gripper
        tf0 = cam_to_base([0, 0, 0, 0, 0, 0], [0.0, 0.0, 300.0], DEFAULT_HAND_EYE)
        bx, by, bz = tf0['base_xyz_mm']
        self.assertGreater(bx, 350.0, tf0)
        self.assertLess(abs(by), 1.0, tf0)
        self.assertGreater(bz, 200.0, tf0)

        # 2) Single-point touch calibration eliminates an injected 18 mm mounting translation error
        obs_q = [0.0, 50.0, -68.0, 10.0, 0.0, 0.0]
        true_cfg = json.loads(json.dumps(DEFAULT_HAND_EYE)) if 'json' in globals() else __import__('json').loads(__import__('json').dumps(DEFAULT_HAND_EYE))
        true_cfg['flange_to_cam']['y_mm'] = -47.0  # shifted +18 mm relative to default -65.0
        cam_pt = [15.0, -10.0, 260.0]
        true_base = cam_to_base(obs_q, cam_pt, true_cfg)['base_xyz_mm']
        from demos import solve_pose_ik, fk_tcp_pose_mm_deg
        rpy_obs = fk_tcp_pose_mm_deg(obs_q)[3:6]
        ik_touch = solve_pose_ik(obs_q, target_pose=true_base + rpy_obs, ref='tcp', max_jump_deg=95.0)
        self.assertTrue(ik_touch['ok'], ik_touch)
        cal = calibrate_touch_offset(obs_q, cam_pt, ik_touch['q'], DEFAULT_HAND_EYE)
        self.assertTrue(cal['ok'], cal)
        self.assertAlmostEqual(cal['before_err_mm'], 18.0, delta=1.5)
        self.assertLess(cal['after_err_mm'], 0.2)

        # 3) Vision planner: approach & pick succeed across typical tabletop points without 129° wrist-flip errors
        pick_tgt = [340.0, 20.0, 320.0]
        app = plan_vision_target(obs_q, pick_tgt, DEFAULT_HAND_EYE, mode='approach', attitude='keep', speed=10)
        self.assertTrue(app['ok'], app)
        self.assertGreaterEqual(len(app['steps']), 1)
        pick = plan_vision_target(obs_q, pick_tgt, DEFAULT_HAND_EYE, mode='pick', attitude='keep',
                                  approach_mm=50.0, grasp_width_mm=12.0, speed=10)
        self.assertTrue(pick['ok'], pick)
        self.assertGreaterEqual(len(pick['steps']), 4)
        self.assertEqual(pick['steps'][-2]['width'], 12.0)

        # Typical tabletop targets from standby / observe with auto & vertical attitudes must converge cleanly
        standby_q = [0.0, 36.0, -62.0, 0.0, 26.0, 0.0]
        for start_q in (standby_q, obs_q):
            for tgt in ([320.0, 0.0, 120.0], [350.0, 80.0, 100.0], [280.0, -90.0, 150.0]):
                for att in ('auto', 'vertical'):
                    with self.subTest(start=start_q[1], tgt=tgt, att=att):
                        pr = plan_vision_target(start_q, tgt, DEFAULT_HAND_EYE, mode='approach', attitude=att, speed=10)
                        self.assertTrue(pr['ok'], pr)
                        self.assertLessEqual(pr.get('max_wrist_jump_deg', 0.0), 110.0, pr)
                        if pr['max_jump_deg'] > 55.0:
                            self.assertGreaterEqual(len(pr['steps']), 2, pr)
                            self.assertEqual(pr['steps'][0]['name'], '安全过渡中转')

        # Below tabletop refused
        low = plan_vision_target(obs_q, [340.0, 0.0, 5.0], DEFAULT_HAND_EYE, mode='approach')
        self.assertFalse(low['ok'])
        # Out-of-reach refused
        far = plan_vision_target(obs_q, [1200.0, 0.0, 200.0], DEFAULT_HAND_EYE, mode='approach')
        self.assertFalse(far['ok'])

        # 4) Station utility APIs save/read/plan without consuming arm ticket (isolated temp config path)
        import services.hand_eye as he_svc
        with tempfile.TemporaryDirectory() as tmp:
            tmp_cfg = Path(tmp) / 'hand_eye.json'
            with patch.object(he_svc, 'CONFIG_PATH', tmp_cfg), Station() as server:
                st = server.dispatch(dict(action='state'))
                g0 = server.dispatch(dict(action='hand_eye_get'))
                self.assertEqual(g0['mount'], 'eye_in_hand')
                s1 = server.dispatch(dict(action='hand_eye_set', config=dict(flange_to_cam=dict(x_mm=12.0, y_mm=-60.0, z_mm=30.0, rx_deg=-15.0, ry_deg=0.0, rz_deg=0.0))))
                self.assertEqual(s1['flange_to_cam']['x_mm'], 12.0)
                self.assertTrue(tmp_cfg.is_file())
                server.controller.data['q'] = list(obs_q)
                vp = server.dispatch(dict(action='vision_plan_target', target_base_mm=pick_tgt, mode='approach'))
                self.assertTrue(vp['ok'], vp)
                # Arm ticket must still work!
                server.dispatch(dict(action='grip', delta=5, rev=st['rev'], ticket=st['ticket']))

    def test_png16_and_ply_encoders(self):
        import zlib
        # 1) Lossless 16-bit PNG encoding & exact pixel round-trip (4x2 with scale=0.5 mm/unit)
        vals = [0, 200, 1000, 2400, 500, 1200, 4000, 0]
        raw = struct.pack('<8H', *vals)
        png = encode_gray_png(raw, 4, 2, bit_depth=16, scale=0.5)
        self.assertEqual(png[:8], b'\x89PNG\r\n\x1a\n')
        ihdr_len, ihdr_tag = struct.unpack_from('>I4s', png, 8)
        self.assertEqual((ihdr_len, ihdr_tag), (13, b'IHDR'))
        w, h, depth, ctype = struct.unpack_from('>IIBB', png, 16)
        self.assertEqual((w, h, depth, ctype), (4, 2, 16, 0))
        idat_off = 8 + 8 + 13 + 4
        idat_len, idat_tag = struct.unpack_from('>I4s', png, idat_off)
        self.assertEqual(idat_tag, b'IDAT')
        decomp = zlib.decompress(png[idat_off + 8:idat_off + 8 + idat_len])
        self.assertEqual(len(decomp), (1 + 4 * 2) * 2)
        row0 = struct.unpack_from('>4H', decomp, 1)
        row1 = struct.unpack_from('>4H', decomp, 10)
        self.assertEqual(row0, (0, 100, 500, 1200))
        self.assertEqual(row1, (250, 600, 2000, 0))

        # 2) ASCII PLY encoder in camera and base frames
        intr = dict(fx=500.0, fy=500.0, cx=2.0, cy=1.0, width=4, height=2)
        ply_cam = encode_depth_ply(raw, 4, 2, 0.5, intr, stride=1).decode('utf-8')
        self.assertIn('element vertex 6', ply_cam)
        ply_base = encode_depth_ply(raw, 4, 2, 0.5, intr, q_deg=[0, 0, 0, 0, 0, 0],
                                    hand_eye_cfg=DEFAULT_HAND_EYE, stride=1).decode('utf-8')
        self.assertIn('element vertex 6', ply_base)

    def test_dataset_recorder_snapshot_episode_and_zip_api(self):
        import io
        import json
        import tempfile
        import zipfile

        with tempfile.TemporaryDirectory() as tmp, Station() as server:
            server.recorder = DatasetRecorder(root_dir=Path(tmp))
            fake_depth = bytearray(4 * 2 * 2)
            for i, v in enumerate((500, 600, 700, 800, 0, 900, 1000, 1100)):
                struct.pack_into('<H', fake_depth, i * 2, v)
            fake_intr = dict(fx=480.0, fy=480.0, cx=2.0, cy=1.0, width=4, height=2)
            server.depth.get_color = Mock(return_value=(b'\xff\xd8\xff\xd9', 'image/jpeg', 4, 2, 1))
            server.depth.get_depth = Mock(return_value=(bytes(fake_depth), 4, 2, 1.0, True, fake_intr, 1))
            server.depth.get_ir = Mock(return_value=(bytes(4 * 2 * 2), 4, 2, 10, 'Y10', 1))
            server.depth.status = Mock(return_value={'running': True, 'align': 'sw', 'aligned': True, 'intrinsics': {'rgb': fake_intr}})

            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                arm_state = server.dispatch(dict(action='state'))
                # Snapshot with PLY
                snap = server.dispatch(dict(action='rec_snapshot', task='test_snap', save_ply=True))
                self.assertTrue(snap['ok'])
                self.assertIn('rgb', snap['files'])
                self.assertIn('depth', snap['files'])
                self.assertIn('ir', snap['files'])
                self.assertIn('ply', snap['files'])
                snap_id = snap['session_id']

                # Episode recording start/wait/stop
                st_rec = server.dispatch(dict(action='rec_start', task='demo_ep', hz=10.0, save_images=True))
                self.assertTrue(st_rec['recording'])
                ep_id = st_rec['session_id']
                time.sleep(0.35)
                st_done = server.dispatch(dict(action='rec_stop'))
                self.assertFalse(st_done['recording'])
                ep_meta = json.loads((Path(tmp) / ep_id / 'meta.json').read_text(encoding='utf-8'))
                self.assertGreaterEqual(ep_meta['frame_count'], 2)

                # Unauthenticated ZIP download rejected (403)
                with self.assertRaises(HTTPError) as exc:
                    urlopen(Request(f'{server.origin}/datasets/{ep_id}.zip', headers={'X-Session': 'bad'}))
                self.assertEqual(exc.exception.code, 403)

                # Traversal ZIP download rejected (404)
                with self.assertRaises(HTTPError) as exc:
                    urlopen(Request(f'{server.origin}/datasets/..%2Fsecret.zip', headers={'X-Session': server.secret}))
                self.assertEqual(exc.exception.code, 404)

                # Authenticated ZIP download succeeds and contains meta.json + frames.jsonl
                with urlopen(Request(f'{server.origin}/datasets/{snap_id}.zip', headers={'X-Session': server.secret})) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(resp.headers.get('Content-Type'), 'application/zip')
                    zbytes = resp.read()
                with zipfile.ZipFile(io.BytesIO(zbytes)) as zf:
                    names = zf.namelist()
                    self.assertIn(f'{snap_id}/meta.json', names)
                    self.assertIn(f'{snap_id}/frames.jsonl', names)
                    self.assertIn(f'{snap_id}/depth/000000.png', names)

                # Delete session cleanly
                st_del = server.dispatch(dict(action='rec_delete', session_id=ep_id))
                self.assertFalse(any(x['id'] == ep_id for x in st_del['sessions']))

                # Original arm ticket must still work!
                server.dispatch(dict(action='grip', delta=5, rev=arm_state['rev'], ticket=arm_state['ticket']))
            finally:
                server.shutdown()
                t.join()

if __name__=='__main__':unittest.main()
