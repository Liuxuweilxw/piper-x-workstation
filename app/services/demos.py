"""Built-in safe demonstration trajectories for PiPER X."""
from __future__ import annotations

from functools import lru_cache
import math
from typing import Any, Callable

from core.config import GRIPPER_TIP_LEN
from core.kinematics import fk_transform, mat3_mul, rot_axis, solve_tip_ik

CHICKEN_CENTER: list[float] = [0.0, 68.0, -78.0, 8.0, 0.0, 0.0]

DemoStep = tuple[str, list[float], float | None, int]


def build_wave_demo(speed: int | float = 15) -> list[DemoStep]:
    """Friendly elevated greeting wave (min_Z > 340 mm throughout)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('抬头就位', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('挥手左摆', [0.0, 55.0, -75.0, -15.0, -38.0, 22.0], 55.0, spd),
        ('挥手右摆', [0.0, 55.0, -75.0, -15.0, 38.0, -22.0], 55.0, spd),
        ('挥手左摆', [0.0, 55.0, -75.0, -15.0, -38.0, 22.0], 55.0, spd),
        ('挥手右摆', [0.0, 55.0, -75.0, -15.0, 38.0, -22.0], 55.0, spd),
        ('挥手回正', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('点头致意', [0.0, 55.0, -75.0, 10.0, 0.0, 0.0], 15.0, spd),
        ('抬头致意', [0.0, 55.0, -75.0, -15.0, 0.0, 0.0], 55.0, spd),
        ('收臂待命', [0.0, 45.0, -55.0, 0.0, 0.0, 0.0], 20.0, spd),
    ]


@lru_cache(maxsize=1)
def _chicken_head_poses() -> tuple[tuple[str, tuple[float, ...]], ...]:
    """Pre-compute exact fixed-gripper-tip orientation waypoints around ``CHICKEN_CENTER``."""
    t0 = fk_transform(CHICKEN_CENTER)
    r0 = [row[:3] for row in t0[:3]]
    p_tip = [t0[i][3] + t0[i][2] * GRIPPER_TIP_LEN for i in range(3)]
    ori_seq: list[tuple[str, float, float, float]] = [
        ('就位中心', 0.0, 0.0, 0.0),
        ('抬头稳姿', -8.0, 0.0, 0.0),
        ('抬头稳姿', -16.0, 0.0, 0.0),
        ('俯仰过中', -8.0, 0.0, 0.0),
        ('俯仰过中', 0.0, 0.0, 0.0),
        ('低头稳姿', 8.0, 0.0, 0.0),
        ('低头稳姿', 16.0, 0.0, 0.0),
        ('回正中心', 8.0, 0.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('左看稳姿', 0.0, 9.0, 0.0),
        ('左看稳姿', 0.0, 18.0, 0.0),
        ('偏航过中', 0.0, 9.0, 0.0),
        ('偏航过中', 0.0, 0.0, 0.0),
        ('右看稳姿', 0.0, -9.0, 0.0),
        ('右看稳姿', 0.0, -18.0, 0.0),
        ('回正中心', 0.0, -9.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('切入环绕', 8.0, 0.0, 0.0),
    ]
    for k in range(13):
        ang = k * (2.0 * math.pi / 12.0)
        ori_seq.append((f'环绕稳姿 {k + 1}/13', 15.0 * math.cos(ang), 16.0 * math.sin(ang), 0.0))
    ori_seq.extend([
        ('回正中心', 8.0, 0.0, 0.0),
        ('回正中心', 0.0, 0.0, 0.0),
        ('腕部旋正', 0.0, 0.0, 35.0),
        ('腕部旋反', 0.0, 0.0, -35.0),
        ('稳姿结束', 0.0, 0.0, 0.0),
    ])
    cur = list(CHICKEN_CENTER)
    out: list[tuple[str, tuple[float, ...]]] = []
    for label, pitch_d, yaw_d, roll_d in ori_seq:
        r_world = mat3_mul(rot_axis('z', math.radians(yaw_d)), rot_axis('y', math.radians(pitch_d)))
        r_des = mat3_mul(mat3_mul(r_world, r0), rot_axis('z', math.radians(roll_d)))
        q_sol = solve_tip_ik(cur, p_tip, r_des)
        out.append((label, tuple(q_sol)))
        cur = q_sol
    return tuple(out)


def build_chicken_head_demo(speed: int | float = 15) -> list[DemoStep]:
    """TCP fixed-point orientation stabilization ('chicken-head') with closed gripper pointer."""
    spd = int(max(5, min(25, speed)))
    return [(label, list(q), 0.0 if i == 0 else None, spd) for i, (label, q) in enumerate(_chicken_head_poses())]


def build_inspect_scan_demo(speed: int | float = 15) -> list[DemoStep]:
    """Elevated multi-angle workspace scan for vision / camera inspection (min_Z > 300 mm)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('抬臂观测位', [0.0, 50.0, -68.0, 10.0, 0.0, 0.0], 0.0, spd),
        ('左前方扫视', [38.0, 52.0, -70.0, 12.0, -14.0, 0.0], None, spd),
        ('左侧俯视', [38.0, 58.0, -78.0, 22.0, -8.0, 0.0], None, spd),
        ('居中俯视', [0.0, 56.0, -76.0, 20.0, 0.0, 0.0], None, spd),
        ('右前方扫视', [-38.0, 52.0, -70.0, 12.0, 14.0, 0.0], None, spd),
        ('右侧俯视', [-38.0, 58.0, -78.0, 22.0, 8.0, 0.0], None, spd),
        ('回归观测中心', [0.0, 48.0, -62.0, 8.0, 0.0, 0.0], None, spd),
    ]


def build_pick_place_demo(speed: int | float = 15) -> list[DemoStep]:
    """Elevated no-load pick-and-place rehearsal (safe tabletop clearance throughout)."""
    spd = int(max(5, min(25, speed)))
    return [
        ('待命高位', [0.0, 50.0, -66.0, 8.0, 0.0, 0.0], 65.0, spd),
        ('左侧预抓取', [32.0, 54.0, -72.0, 12.0, 0.0, 0.0], 70.0, spd),
        ('下探取物模拟', [32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 70.0, spd),
        ('闭合夹爪', [32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 10.0, spd),
        ('垂直抬升', [32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 10.0, spd),
        ('平移至右侧', [-32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 10.0, spd),
        ('下探放置模拟', [-32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 10.0, spd),
        ('松开夹爪', [-32.0, 62.0, -82.0, 16.0, 0.0, 0.0], 70.0, spd),
        ('抬升撤离', [-32.0, 48.0, -64.0, 8.0, 0.0, 0.0], 40.0, spd),
        ('返回待命高位', [0.0, 46.0, -56.0, 0.0, 0.0, 0.0], 15.0, spd),
    ]


def build_wrist_dance_demo(speed: int | float = 15) -> list[DemoStep]:
    """Gentle 6-axis sweep to verify joint smoothness and cable slack after power-on."""
    spd = int(max(5, min(25, speed)))
    return [
        ('安全起始位', [0.0, 48.0, -64.0, 0.0, 0.0, 0.0], 25.0, spd),
        ('底座左转检查', [30.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('底座右转检查', [-30.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('回正底座', [0.0, 48.0, -64.0, 0.0, 0.0, 0.0], None, spd),
        ('肩肘轻展', [0.0, 60.0, -80.0, 0.0, 0.0, 0.0], None, spd),
        ('腕部俯仰', [0.0, 56.0, -76.0, -20.0, 0.0, 0.0], None, spd),
        ('腕部偏摆', [0.0, 56.0, -76.0, 0.0, 28.0, 0.0], None, spd),
        ('腕部反摆', [0.0, 56.0, -76.0, 0.0, -28.0, 0.0], None, spd),
        ('末端旋转正向', [0.0, 56.0, -76.0, 0.0, 0.0, 45.0], 60.0, spd),
        ('末端旋转反向', [0.0, 56.0, -76.0, 0.0, 0.0, -45.0], 10.0, spd),
        ('归位待命', [0.0, 45.0, -56.0, 0.0, 0.0, 0.0], 20.0, spd),
    ]


DEMO_CATALOG: list[dict[str, Any]] = [
    {
        'id': 'wave',
        'name': '挥手打招呼',
        'tag': '展示',
        'desc': '抬起至安全高位（离地 > 34 cm），张开夹爪左右挥手两次并点头致意。',
        'default_speed': 15,
    },
    {
        'id': 'chicken_head',
        'name': '鸡头防抖（定点稳姿）',
        'tag': '逆解',
        'desc': '锁定夹爪尖端空间坐标不动，6 轴联动完成俯仰、偏航、360° 环绕与腕部自转。',
        'default_speed': 15,
    },
    {
        'id': 'inspect_scan',
        'name': '视觉巡检扫描',
        'tag': '视觉',
        'desc': '高位平缓扫视左/中/右桌面视角，便于检查 Dabai 视野与手眼观测覆盖。',
        'default_speed': 15,
    },
    {
        'id': 'pick_place_demo',
        'name': '空载抓取放置演示',
        'tag': '流程',
        'desc': '高安全高度空载模拟左侧抓取、抬升、平移至右侧、放下并张开夹爪撤离。',
        'default_speed': 15,
    },
    {
        'id': 'wrist_dance',
        'name': '六轴舒展与腕部联检',
        'tag': '自检',
        'desc': '依次轻幅运动 J1–J6 与夹爪，检查线束余量、异响和各轴运动顺畅度。',
        'default_speed': 12,
    },
]

_DEMO_BUILDERS: dict[str, tuple[str, Callable[[int | float], list[DemoStep]]]] = {
    'wave': ('挥手打招呼', build_wave_demo),
    'chicken_head': ('鸡头防抖（定点稳姿）', build_chicken_head_demo),
    'inspect_scan': ('视觉巡检扫描', build_inspect_scan_demo),
    'pick_place_demo': ('空载抓取放置演示', build_pick_place_demo),
    'wrist_dance': ('六轴舒展与腕部联检', build_wrist_dance_demo),
}


def build_demo(name: str | None, speed: int | float = 15) -> tuple[str | None, list[DemoStep] | None]:
    """Return ``(title, steps)`` for a catalog demo id, or ``(None, None)`` if unknown."""
    if not name:
        return None, None
    entry = _DEMO_BUILDERS.get(name)
    if not entry:
        return None, None
    title, fn = entry
    return title, fn(speed)


__all__ = [
    'CHICKEN_CENTER',
    'DEMO_CATALOG',
    'build_wave_demo',
    'build_chicken_head_demo',
    'build_inspect_scan_demo',
    'build_pick_place_demo',
    'build_wrist_dance_demo',
    'build_demo',
]
