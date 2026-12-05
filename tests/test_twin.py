"""Digital-twin tests (no ROS). Run: MUJOCO_GL=egl python3 -m pytest -q tests/test_twin.py"""
import math
import os
import random
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "third_party/magician_ros2/dobot_kinematics"))   # varsa (isteğe bağlı)
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from dobot_twin import kinematics as K  # noqa: E402
from dobot_twin.sim import MOVJ_XYZ, MOVL_XYZ, DobotTwin  # noqa: E402


def cmd(tw, x, y, z):
    return K.cup_to_reported((x, y, z - tw.p.arm.base_height), 0.0, tw.p.arm)


def move(tw, mt, pose, v=1.0):
    ok, msg = tw.ptp(mt, pose, v, v)
    assert ok, msg
    assert tw.run_until_idle(20)
    assert not tw.alarm


def kinds(tw):
    return [e.kind for e in tw.events]


@pytest.fixture(scope="module")
def tw():
    t = DobotTwin()
    yield t
    t.close()


def test_kinematics_match_magician_ros2():
    calc_inv_kin = pytest.importorskip("dobot_kinematics.dobot_inv_kin").calc_inv_kin   # magician_ros2 sürücüsü yoksa atla
    random.seed(0)
    n = 0
    for _ in range(500):
        j = (random.uniform(-120, 120), random.uniform(-4, 85), random.uniform(-14, 58), random.uniform(-100, 100))
        if not K.joints_ok(j)[0]:
            continue
        pose = K.fk_deg(j)
        assert np.allclose(K.ik_deg(pose), j, atol=1e-9)
        drv = calc_inv_kin(*pose)                       # the real driver's IK (J4 returned as r = J1 + J4)
        assert np.allclose(drv[:3], j[:3], atol=1e-9) and abs(drv[3] - (j[0] + j[3])) < 1e-9
        n += 1
    assert n > 300


def test_joint_limit_rules():
    assert K.joints_ok((0, 0, 0, 0))[0]
    assert not K.joints_ok((130, 0, 0, 0))[0]
    assert not K.joints_ok((0, 60, 0, 0))[0]            # J3 min rises to 5 once J2 > 40
    assert K.joints_ok((0, 60, 10, 0))[0]


def test_validation_rejects_out_of_reach(tw):
    tw.reset(0)
    assert not tw.ptp(MOVJ_XYZ, (400, 0, 0, 0))[0]
    assert not tw.ptp(MOVL_XYZ, (100, 0, -140, 0))[0]
    assert tw.ptp(MOVJ_XYZ, (180, 40, 20, 0))[0]


def test_static_pick_delivers(tw):
    tw.reset(0)
    p = tw.p
    i = tw.spawn("green", lateral=0.003, yaw=0.4, along=-0.03)
    for _ in range(30):
        tw.step(0.01)
    x, y, _ = tw.part_states()[0]["pos"]
    top = p.conveyor.height + p.parts.size
    tw.suction(True)
    move(tw, MOVJ_XYZ, cmd(tw, x, y, top + 0.03))
    move(tw, MOVL_XYZ, cmd(tw, x, y, top + 0.001), 0.5)
    tw.step(0.2)
    assert tw.held == i
    move(tw, MOVL_XYZ, cmd(tw, x, y, top + 0.05))
    bx, by = p.bins.positions["green"]
    move(tw, MOVJ_XYZ, cmd(tw, bx, by, 0.08))
    tw.suction(False)
    tw.step(1.5)
    assert "delivered" in kinds(tw), kinds(tw)


def test_misaligned_cup_does_not_grip(tw):
    tw.reset(0)
    p = tw.p
    tw.spawn("red", along=-0.03)
    tw.step(0.3)
    x, y, _ = tw.part_states()[0]["pos"]
    top = p.conveyor.height + p.parts.size
    tw.suction(True)
    move(tw, MOVJ_XYZ, cmd(tw, x, y + 0.009, top + 0.03))     # 9 mm off centre: the 20 mm cup overhangs the edge
    move(tw, MOVL_XYZ, cmd(tw, x, y + 0.009, top + 0.001), 0.5)
    tw.step(0.2)
    assert tw.held == -1


def test_moving_belt_intercept(tw):
    tw.reset(0)
    p = tw.p
    top = p.conveyor.height + p.parts.size
    tw.suction(True)                                            # park the cup over the belt first, then feed
    move(tw, MOVJ_XYZ, cmd(tw, p.conveyor.center[0], -0.03, top + 0.03))
    move(tw, MOVL_XYZ, cmd(tw, p.conveyor.center[0], -0.03, top + 0.001), 0.5)
    tw.spawn("blue", lateral=0.002)
    tw.conveyor(0.06)
    for _ in range(1500):
        tw.step(0.01)
        if tw.held >= 0:
            break
    assert tw.held >= 0


def test_unpicked_part_falls_off_belt(tw):
    tw.reset(0)
    tw.spawn("yellow", along=0.2)
    tw.conveyor(0.12)
    for _ in range(600):
        tw.step(0.01)
    assert "fell_off_belt" in kinds(tw), kinds(tw)


def test_pressing_into_part_is_recorded(tw):
    tw.reset(0)
    p = tw.p
    tw.spawn("red", along=-0.03)
    tw.step(0.3)
    x, y, _ = tw.part_states()[0]["pos"]
    top = p.conveyor.height + p.parts.size
    move(tw, MOVJ_XYZ, cmd(tw, x, y, top + 0.03))
    move(tw, MOVL_XYZ, cmd(tw, x, y, top - 0.008), 0.5)        # suction off, 8 mm too low
    assert "crushed" in kinds(tw), kinds(tw)


def test_same_seed_same_scenario():
    a, b = DobotTwin(render=False), DobotTwin(render=False)
    a.reset(7); b.reset(7)
    a.schedule_parts(5); b.schedule_parts(5)
    assert a.schedule == b.schedule
    a.reset(8); a.schedule_parts(5)
    assert a.schedule != b.schedule


def test_camera_backprojection(tw):
    tw.reset(1)
    tw.spawn("green", lateral=0.0, along=-0.10)
    tw.step(0.3)
    rgb, depth = tw.camera()
    c, m, d = tw.p.camera, tw.m, tw.d
    cid = m.camera("d435i_color").id
    R = d.cam_xmat[cid].reshape(3, 3) @ np.diag([1, -1, -1])
    f = rgb.astype(float) / 255                                  # lit colours differ from albedo: use dominance
    mask = (f[..., 1] > f[..., 0] + 0.25) & (f[..., 1] > f[..., 2] + 0.25)
    v, u = np.nonzero(mask)
    z = np.median(depth[mask][depth[mask] > 0]) / 1000
    pw = d.cam_xpos[cid] + R @ np.array([(u.mean() - c.cx) / c.fx * z, (v.mean() - c.cy) / c.fy * z, z])
    gt = tw.part_states()[0]["pos"]
    assert np.linalg.norm(pw[:2] - gt[:2]) < 0.003
    assert abs(pw[2] - (gt[2] + tw.p.parts.size / 2)) < 0.004


def test_camera_backprojection_fablab_off_centre_principal_point():
    """The FabLab layout: rotated belt, real intrinsics with an off-centre principal point (cx 330.7)."""
    from dobot_twin.params import TwinParams
    tw = DobotTwin(TwinParams.fablab())
    tw.reset(1)
    tw.spawn("yellow", lateral=0.02, along=-0.20)   # the yellow tray is outside the view
    tw.step(0.3)
    rgb, depth = tw.camera()
    c, m, d = tw.p.camera, tw.m, tw.d
    cid = m.camera("d435i_color").id
    R = d.cam_xmat[cid].reshape(3, 3) @ np.diag([1, -1, -1])
    f = rgb.astype(float) / 255
    mask = (f[..., 0] > 0.6) & (f[..., 1] > 0.6) & (f[..., 2] < 0.35)
    v, u = np.nonzero(mask)
    z = np.median(depth[mask][depth[mask] > 0]) / 1000
    pw = d.cam_xpos[cid] + R @ np.array([(u.mean() - c.cx) / c.fx * z, (v.mean() - c.cy) / c.fy * z, z])
    gt = tw.part_states()[0]["pos"]
    assert np.linalg.norm(pw[:2] - gt[:2]) < 0.003
    tw.close()
