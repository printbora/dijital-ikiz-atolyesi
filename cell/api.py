"""Cell API: the only thing the pick-and-place controller talks to. PROTECTED.

The same interface has two backends:
  SimCell  (this file)      - in-process MuJoCo twin, deterministic, used for evaluation
  RosCell  (cell/ros_cell.py) - magician_ros2 + realsense2_camera (+ conveyor topics): the real cell or twin_node
so a controller that scores well here runs unchanged on the hardware.

Frames: all positions are in `magician_base_link` (metres): origin on the J1 axis at the height of the J2 axis,
x forward, y left, z up. The table is at z = -0.1313, the belt top at z = BELT_TOP.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from dobot_twin import kinematics as K
from dobot_twin.params import TwinParams


@dataclass
class Frame:
    t: float                    # capture time [s] (cell clock)
    rgb: np.ndarray             # HxWx3 uint8, RGB
    depth_mm: np.ndarray        # HxW uint16, aligned to rgb, 0 = no data
    K: np.ndarray               # 3x3 intrinsics
    T_base_cam: np.ndarray      # 4x4: camera optical frame (x right, y down, z forward) -> magician_base_link


@dataclass
class CellInfo:
    """Static layout of the cell (on the real cell: from the setup config / calibration)."""
    belt_axis: tuple            # unit vector (base frame) parts travel along
    belt_center: tuple          # (x, y) of the belt centre line middle, base frame
    belt_length: float
    belt_width: float
    belt_top_z: float           # belt surface z, base frame
    belt_max_speed: float       # m/s
    part_size: float            # cube edge [m]
    part_colors: tuple          # names: red, green, blue, yellow
    bins: dict                  # colour -> (x, y) of the tray centre, base frame
    bin_drop_z: float           # a safe cup-lip height to release above a tray
    cup_radius: float


class Cell:
    """Interface. Motion targets are for the SUCTION CUP LIP (the API converts to the driver's wrist point)."""
    info: CellInfo

    def now(self) -> float: ...
    def sleep(self, dt: float) -> None: ...
    def frame(self) -> Frame: ...
    def move(self, xyz, r_deg: float = 0.0, linear: bool = False, speed: float = 1.0, wait: bool = True) -> bool:
        """Move the cup lip to xyz (base frame, metres). linear=True: straight line (MOVL), else joint move
        (MOVJ). speed in (0, 1] scales velocity and acceleration. Returns False if the target is rejected."""
    def busy(self) -> bool: ...
    def wait_idle(self, timeout: float = 20.0) -> bool: ...
    def reachable(self, xyz, r_deg: float = 0.0, linear: bool = False) -> bool: ...
    def cup_position(self): ...
    def suction(self, on: bool) -> None: ...
    def conveyor(self, speed: float) -> None: ...
    def conveyor_speed(self) -> float: ...


def _info_from_params(p: TwinParams, base_h: float) -> CellInfo:
    cv = p.conveyor
    return CellInfo(belt_axis=(cv.direction[0], cv.direction[1], 0.0), belt_center=tuple(cv.center),
                    belt_length=cv.length, belt_width=cv.belt_width, belt_top_z=cv.height - base_h,
                    belt_max_speed=cv.max_speed, part_size=p.parts.size, part_colors=tuple(p.parts.colors),
                    bins={k: tuple(v) for k, v in p.bins.positions.items()}, bin_drop_z=0.06 - base_h,
                    cup_radius=p.arm.suction_radius)


class SimCell(Cell):
    """In-process twin backend. `calib_error` = (dx, dy, dz, droll, dpitch, dyaw) of the TRUE camera relative to
    the nominal extrinsic the controller receives (models hand-eye calibration error)."""

    def __init__(self, twin, nominal_T_base_cam: np.ndarray, frame_latency: float = 0.0):
        self.tw = twin
        self.p = twin.p
        self.info = _info_from_params(self.p, self.p.arm.base_height)
        self._T = nominal_T_base_cam
        self._K = np.array([[self.p.camera.fx, 0, self.p.camera.cx], [0, self.p.camera.fy, self.p.camera.cy],
                            [0, 0, 1.0]])
        self._last = None
        self.frames_rendered = 0

    def now(self):
        return self.tw.t

    def sleep(self, dt):
        self.tw.step(max(self.tw.m.opt.timestep, float(dt)))

    def frame(self):
        period = 1.0 / self.p.camera.fps
        if self._last is None or self.tw.t - self._last.t >= period - 1e-9:
            rgb, depth = self.tw.camera(depth=True)
            self._last = Frame(self.tw.t, rgb, depth, self._K.copy(), self._T.copy())
            self.frames_rendered += 1
        return self._last

    def _cmd(self, xyz, r_deg):
        return K.cup_to_reported(tuple(xyz), r_deg, self.p.arm)

    def reachable(self, xyz, r_deg=0.0, linear=False):
        return self.tw.validate(2 if linear else 1, self._cmd(xyz, r_deg))[0]

    def move(self, xyz, r_deg=0.0, linear=False, speed=1.0, wait=True):
        ok, _ = self.tw.ptp(2 if linear else 1, self._cmd(xyz, r_deg), speed, speed)
        if ok and wait:
            self.wait_idle()
        return ok and not self.tw.alarm

    def busy(self):
        return self.tw.busy

    def wait_idle(self, timeout=20.0):
        end = self.tw.t + timeout
        while self.tw.busy and self.tw.t < end and not self.tw.alarm:
            self.tw.step(0.01)
        return not self.tw.busy

    def cup_position(self):
        return K.reported_to_cup(self.tw.pose(), self.p.arm)

    def suction(self, on):
        self.tw.suction(bool(on))

    def conveyor(self, speed):
        self.tw.conveyor(speed)

    def conveyor_speed(self):
        return self.tw.belt_speed


def camera_extrinsic(twin) -> np.ndarray:
    """TRUE camera optical frame -> magician_base_link of the twin's current camera pose."""
    m, d = twin.m, twin.d
    cid = m.camera("d435i_color").id
    T = np.eye(4)
    T[:3, :3] = d.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = d.cam_xpos[cid] - np.array([0, 0, twin.p.arm.base_height])
    return T


def perturb_camera(twin, dx, dy, dz, droll, dpitch, dyaw):
    """Move the twin's (true) camera by a small rigid offset (metres / degrees) - calibration error model."""
    import mujoco
    m = twin.m
    cid = m.camera("d435i_color").id
    m.cam_pos[cid] += np.array([dx, dy, dz])
    q = np.zeros(4)
    mujoco.mju_euler2Quat(q, np.radians([droll, dpitch, dyaw]), "xyz")
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, q, m.cam_quat[cid].copy())
    m.cam_quat[cid] = out
    mujoco.mj_forward(m, twin.d)
