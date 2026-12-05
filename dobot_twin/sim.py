"""Dobot Magician + conveyor + D435i digital twin (MuJoCo).

The arm is position-controlled (steppers): it follows planned joint trajectories exactly and is driven by setting
qpos; parts, belt transport and suction are physical. The command surface mirrors magician_ros2
(PTP motion types, suction on/off, validation) plus the conveyor, so the same client code runs on the real robot.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import kinematics as K
from .params import TwinParams
from .scene import PARK_X, build_mjcf

MOVJ_XYZ, MOVL_XYZ, MOVJ_ANGLE, MOVL_ANGLE = 1, 2, 4, 5


def _trapezoid(dist, vmax, amax):
    """Duration and position-fraction function of a rest-to-rest trapezoidal profile."""
    if dist <= 1e-12:
        return 0.0, lambda t: 1.0
    ta = vmax / amax
    if amax * ta * ta >= dist:                       # triangular
        ta = math.sqrt(dist / amax)
        vmax = amax * ta
        tc = 0.0
    else:
        tc = (dist - amax * ta * ta) / vmax
    T = 2 * ta + tc

    def s(t):
        t = min(max(t, 0.0), T)
        if t < ta:
            x = 0.5 * amax * t * t
        elif t < ta + tc:
            x = 0.5 * amax * ta * ta + vmax * (t - ta)
        else:
            u = T - t
            x = dist - 0.5 * amax * u * u
        return x / dist
    return T, s


def _shift(a, dy, dx, fill):
    """a shifted by (dy, dx) pixels (out-of-image pixels = fill)."""
    out = np.full_like(a, fill)
    h, w = a.shape
    out[max(0, dy):h + min(0, dy), max(0, dx):w + min(0, dx)] = a[max(0, -dy):h + min(0, -dy), max(0, -dx):w + min(0, -dx)]
    return out


def d435_depth_artifacts(z, c, rng):
    """Stereo-depth defects of a D435 on a rendered depth image z [m, HxW]: returns z with 0 = no data.
    Occlusion shadows left of near objects, the invalid left band, holes and flying pixels along depth edges.
    Deterministic for a given rng; depends only on the depth image, so it is identical on every renderer up to the
    renderers' own (sub-pixel) differences, which it hides."""
    h, w = z.shape
    zc = np.maximum(z, 1e-3)
    # (1)+(2) the right imager sees pixel u at u - disparity; pixels whose ray is blocked by a nearer surface to
    # their right (ordering violated), or that fall outside the right image, have no stereo match
    xr = np.arange(w, dtype=np.float64)[None, :] - c.fx * c.stereo_baseline / zc
    min_right = np.full_like(xr, np.inf)
    min_right[:, :-1] = np.minimum.accumulate(xr[:, ::-1], axis=1)[:, ::-1][:, 1:]
    invalid = (min_right < xr - 0.5) | (xr < 0)
    # (3) edge band: a depth step between 4-neighbours, widened by a per-frame random 1..edge_band_px
    jump = np.zeros((h, w), bool)
    for dy, dx in ((0, 1), (1, 0)):
        nb = _shift(z, dy, dx, np.nan)
        e = np.abs(z - nb) > c.edge_jump
        jump |= e | _shift(e, -dy, -dx, False)
    lo, hi = z.copy(), z.copy()
    band = jump.copy()
    for _ in range(int(rng.integers(1, max(1, c.edge_band_px) + 1))):
        nxt = band.copy()
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            nxt |= _shift(band, dy, dx, False)
            lo = np.fmin(lo, _shift(lo, dy, dx, np.nan))
            hi = np.fmax(hi, _shift(hi, dy, dx, np.nan))
        band = nxt
    r = rng.random((h, w))
    out = z.copy()
    fly = band & (r >= c.edge_hole_prob) & (r < c.edge_hole_prob + c.edge_flying_prob)
    out[fly] = (lo + rng.random((h, w)) * (hi - lo))[fly]
    out[(band & (r < c.edge_hole_prob)) | invalid] = 0.0
    return out


@dataclass
class Motion:
    kind: int
    start_t: float
    duration: float
    path: object                     # t_rel -> joints (deg)
    target_joints: tuple
    target_pose: tuple


@dataclass
class Event:
    t: float
    kind: str                        # delivered / wrong_bin / dropped / fell_off_belt / crushed / knocked / alarm / grasp / release / no_seal
    part: int = -1
    info: str = ""


@dataclass
class PartState:
    color: str
    active: bool = False
    spawn_t: float = 0.0
    done: bool = False               # counted (delivered / lost)
    grasped_ever: bool = False


class DobotTwin:
    def __init__(self, params: TwinParams | None = None, render: bool = True):
        self.p = params or TwinParams()
        self.m = mujoco.MjModel.from_xml_string(build_mjcf(self.p))
        self.d = mujoco.MjData(self.m)
        self._jadr = {n: self.m.jnt_qposadr[self.m.joint(n).id] for n in ("j1", "j2", "j3", "jm1", "jm2", "j4")}
        self._vadr = {n: self.m.jnt_dofadr[self.m.joint(n).id] for n in self._jadr}
        self._part_q = [self.m.jnt_qposadr[self.m.joint(f"part_{i}").id] for i in range(self.p.parts.max_parts)]
        self._part_v = [self.m.jnt_dofadr[self.m.joint(f"part_{i}").id] for i in range(self.p.parts.max_parts)]
        self._part_body = [self.m.body(f"part_{i}").id for i in range(self.p.parts.max_parts)]
        self._part_geom = [self.m.geom(f"part_{i}").id for i in range(self.p.parts.max_parts)]
        self._geom_part = {g: i for i, g in enumerate(self._part_geom)}
        self._weld = [self.m.equality(f"suck_{i}").id for i in range(self.p.parts.max_parts)]
        self._belt_q = self.m.jnt_qposadr[self.m.joint("belt").id]
        self._belt_v = self.m.jnt_dofadr[self.m.joint("belt").id]
        self._tool = self.m.body("tool").id
        self._lip = self.m.site("cup_lip").id
        self._robot_geoms = {g for g in range(self.m.ngeom) if self.m.geom_contype[g] == 2}
        self._renderer = None
        self._render_ok = render
        self.color_mix = None             # optional 3x4 colour response of the camera (see camera())
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self, seed: int = 0):
        mujoco.mj_resetData(self.m, self.d)
        self.rng = np.random.default_rng(seed)
        self.seed = int(seed)
        self.t = 0.0
        self.joints = tuple(self.p.arm.home_deg)
        self.motion: Motion | None = None
        self.queue: list = []
        self.alarm = ""
        self.suction_on = False
        self.held = -1
        self.belt_cmd = 0.0
        self.belt_speed = 0.0
        self.parts = [PartState("gray") for _ in range(self.p.parts.max_parts)]
        self.events: list[Event] = []
        self._no_seal_t: dict = {}
        self._released_t: dict = {}       # part -> time the suction let it go
        self._rest_t: dict = {}           # part -> time it came to rest (above table height, in a tray)
        self.belt_odo = 0.0               # belt travel [m] (a cube on the belt moves with it)
        self._knock_pending: dict = {}    # part -> (t, by whom, along, across, belt_odo) at the contact
        self._knock_cool: dict = {}       # part -> no new knock before this time
        self.schedule: list = []          # (t, color, lateral_offset, yaw)
        for i in range(self.p.parts.max_parts):
            self._park(i)
        self._apply_joints(self.joints, np.zeros(4))
        mujoco.mj_forward(self.m, self.d)

    def _park(self, i):
        q, v = self._part_q[i], self._part_v[i]
        self.d.qpos[q:q + 7] = [PARK_X + 0.1 * i, 1.0, self.p.parts.size / 2, 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = 0
        self.d.eq_active[self._weld[i]] = 0

    def _apply_joints(self, j, jd):
        """Dobot-convention degrees -> MuJoCo hinge angles (URDF chain incl. mimic joints)."""
        j1, j2, j3, j4 = (math.radians(a) for a in j)
        w1, w2, w3, w4 = (math.radians(a) for a in jd)
        vals = {"j1": (j1, w1), "j2": (j2, w2), "j3": (j3 - j2, w3 - w2), "jm1": (-j2, -w2),
                "jm2": (-(j3 - j2), -(w3 - w2)), "j4": (j4, w4)}
        for n, (qv, vv) in vals.items():
            self.d.qpos[self._jadr[n]] = qv
            self.d.qvel[self._vadr[n]] = vv

    # ------------------------------------------------------------------ commands (magician_ros2 surface)
    def validate(self, motion_type, target):
        """Like dobot_PTP_validation_service: (ok, message)."""
        if motion_type in (MOVJ_XYZ, MOVL_XYZ):
            jt = K.ik_deg(target, self.p.arm)
            if jt is None:
                return False, "Inv Kin solving error!"
        elif motion_type in (MOVJ_ANGLE, MOVL_ANGLE):
            jt = tuple(target)
        else:
            return False, "Wrong trajectory type!"
        ok, why = K.joints_ok(jt, self.p.arm)
        if not ok:
            return False, f"Joint limits violated ({why})"
        if motion_type in (MOVL_XYZ, MOVL_ANGLE):
            start = K.fk_deg(self._end_joints(), self.p.arm)
            end = target if motion_type == MOVL_XYZ else K.fk_deg(jt, self.p.arm)
            for k in range(1, 41):
                u = k / 40
                pt = [a + (b - a) * u for a, b in zip(start, end)]
                jj = K.ik_deg(pt, self.p.arm)
                if jj is None or not K.joints_ok(jj, self.p.arm)[0]:
                    return False, "Joint limits violated on the linear path"
        return True, "Trajectory is safe and feasible."

    def ptp(self, motion_type, target, velocity_ratio=1.0, acceleration_ratio=1.0):
        """Queue a point-to-point motion (PointToPoint.action goal). Returns (accepted, message)."""
        ok, msg = self.validate(motion_type, target)
        if not ok:
            return False, msg
        self.queue.append((int(motion_type), tuple(float(v) for v in target),
                           max(0.01, min(1.0, velocity_ratio)), max(0.01, min(1.0, acceleration_ratio))))
        return True, msg

    def suction(self, enable: bool):
        self.suction_on = bool(enable)
        if not enable and self.held >= 0:
            self.d.eq_active[self._weld[self.held]] = 0
            self._released_t[self.held] = self.t       # the part may still sit a few mm inside the cup: not "crushed"
            self.events.append(Event(self.t, "release", self.held))
            self.held = -1
        return True

    def conveyor(self, speed_mps: float):
        """Belt speed command (m/s, sign = direction); clamped to the kit's 120 mm/s."""
        self.belt_cmd = max(-self.p.conveyor.max_speed, min(self.p.conveyor.max_speed, float(speed_mps)))

    @property
    def busy(self) -> bool:
        return self.motion is not None or bool(self.queue)

    def pose(self):
        return K.fk_deg(self.joints, self.p.arm)

    def _end_joints(self):
        """Joint target at the end of everything already queued (the next motion starts there)."""
        j = self.motion.target_joints if self.motion else self.joints
        for mt, tgt, _, _ in self.queue:
            j = K.ik_deg(tgt, self.p.arm) if mt in (MOVJ_XYZ, MOVL_XYZ) else tgt
        return tuple(j)

    def _start_next(self):
        mt, tgt, vr, ar = self.queue.pop(0)
        a = self.p.arm
        j0 = self.joints
        if mt in (MOVJ_XYZ, MOVJ_ANGLE):
            j1 = K.ik_deg(tgt, a) if mt == MOVJ_XYZ else tgt
            dist = max(abs(b - c) for b, c in zip(j1, j0))
            T, s = _trapezoid(dist, a.joint_vel_dps * vr, a.joint_acc_dps2 * ar)
            path = lambda t, j0=j0, j1=j1, s=s: tuple(c + (b - c) * s(t) for b, c in zip(j1, j0))  # noqa: E731
        else:
            p0 = K.fk_deg(j0, a)
            p1 = tgt if mt == MOVL_XYZ else K.fk_deg(tgt, a)
            dist = math.dist(p0[:3], p1[:3]) / 1000
            rot = abs(p1[3] - p0[3])
            T, s = _trapezoid(max(dist, rot * 1e-3), a.cart_vel_mps * vr, a.cart_acc_mps2 * ar)

            def path(t, p0=p0, p1=p1, s=s):
                u = s(t)
                return K.ik_deg([c + (b - c) * u for b, c in zip(p1, p0)], a)
            j1 = K.ik_deg(p1, a)
        self.motion = Motion(mt, self.t + a.cmd_latency, T, path, tuple(j1), tuple(K.fk_deg(j1, a)))

    # ------------------------------------------------------------------ scenario
    def schedule_parts(self, n=6, period=(2.5, 5.0), colors=None, lateral=0.012, start=0.5):
        """Random arrivals at the upstream end of the belt (deterministic per reset seed)."""
        colors = colors or list(self.p.parts.colors)
        t = start
        for _ in range(n):
            self.schedule.append((t, str(self.rng.choice(colors)), float(self.rng.uniform(-lateral, lateral)),
                                  float(self.rng.uniform(-math.pi, math.pi))))
            t += float(self.rng.uniform(*period))
        self.schedule.sort()

    def _belt_coords(self, x, y):
        """World (x, y) -> (along, across) belt coordinates: along the travel direction from the belt middle,
        across to its right (= +x for the default belt that runs along +y)."""
        cv = self.p.conveyor
        dx, dy = x - cv.center[0], y - cv.center[1]
        ux, uy = cv.direction
        return dx * ux + dy * uy, dx * uy - dy * ux

    def _spawn_zone_free(self, clearance=0.06):
        cv = self.p.conveyor
        a0 = -cv.length / 2 + 0.05
        for i, ps in enumerate(self.parts):
            if ps.active and not ps.done and i != self.held:
                x, y, z = self.d.xpos[self._part_body[i]]
                if abs(self._belt_coords(x, y)[0] - a0) < clearance and z < cv.height + 0.05:
                    return False
        return True

    def spawn(self, color, lateral=0.0, yaw=0.0, along=None):
        """Put a part on the belt: `along` = distance from the belt middle in the travel direction (default: the
        upstream end), `lateral` = offset to the right of the centre line."""
        free = [i for i, ps in enumerate(self.parts) if not ps.active]
        if not free:
            return -1
        i = free[0]
        cv = self.p.conveyor
        a = (-cv.length / 2 + 0.05) if along is None else along
        ux, uy = cv.direction
        q = self._part_q[i]
        self.d.qpos[q:q + 3] = [cv.center[0] + a * ux + lateral * uy, cv.center[1] + a * uy - lateral * ux,
                                cv.height + self.p.parts.size / 2 + 0.001]
        self.d.qpos[q + 3:q + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.d.qvel[self._part_v[i]:self._part_v[i] + 6] = 0
        self.m.geom_rgba[self._part_geom[i]][:3] = self.p.parts.colors[color]
        self.parts[i] = PartState(color, True, self.t)
        return i

    # ------------------------------------------------------------------ simulation
    def step(self, dt: float | None = None):
        dt = dt or self.m.opt.timestep
        n = max(1, int(round(dt / self.m.opt.timestep)))
        for _ in range(n):
            self._substep()

    def _substep(self):
        h = self.m.opt.timestep
        self.t += h
        # the operator places the next part at the upstream end when it is due AND the spot is free
        # (a stopped belt therefore also stops the supply - stop-and-go costs throughput)
        if self.schedule and self.schedule[0][0] <= self.t and self._spawn_zone_free():
            _, c, lat, yaw = self.schedule.pop(0)
            self.spawn(c, lat, yaw)
        # arm
        if self.motion is None and self.queue and not self.alarm:
            self._start_next()
        jd = (0.0, 0.0, 0.0, 0.0)
        if self.motion is not None and self.t >= self.motion.start_t:
            tr = self.t - self.motion.start_t
            j = self.motion.path(min(tr, self.motion.duration))
            if j is None or not K.joints_ok(j, self.p.arm)[0]:
                self.alarm = "motion left the workspace"
                self.events.append(Event(self.t, "alarm", info=self.alarm))
                self.motion, self.queue = None, []
            else:
                jd = tuple((b - c) / h for b, c in zip(j, self.joints))
                self.joints = tuple(j)
                if tr >= self.motion.duration:
                    self.joints = self.motion.target_joints
                    self.motion = None
        self._apply_joints(self.joints, jd)
        # belt
        dv = self.belt_cmd - self.belt_speed
        self.belt_speed += max(-self.p.conveyor.max_acc * h, min(self.p.conveyor.max_acc * h, dv))
        self.d.qpos[self._belt_q] = 0.0
        self.d.qvel[self._belt_v] = self.belt_speed
        mujoco.mj_step(self.m, self.d)
        self._apply_joints(self.joints, jd)       # stepper arm: physics never moves it
        self.d.qpos[self._belt_q] = 0.0
        self.belt_odo += self.belt_speed * h
        self._suction_physics()
        self._knock_check()
        self._bookkeeping()

    def _on_belt(self, i):
        cv, hs = self.p.conveyor, self.p.parts.size / 2
        x, y, z = self.d.xpos[self._part_body[i]]
        along, across = self._belt_coords(x, y)
        return (abs(across) < cv.belt_width / 2 and abs(along) < cv.length / 2 - 0.02
                and abs(z - (cv.height + hs)) < 0.004 and i != self.held)

    def _suction_physics(self):
        lip = self.d.site_xpos[self._lip]
        hs = self.p.parts.size / 2
        for i, ps in enumerate(self.parts):
            if not ps.active or ps.done or i == self.held:
                continue
            c = self.d.xpos[self._part_body[i]]
            R = self.d.xmat[self._part_body[i]].reshape(3, 3)
            top_z = c[2] + hs * abs(R[2, 2]) + hs * (abs(R[2, 0]) + abs(R[2, 1]))
            rel = R.T @ (lip - c)                          # lip in the cube frame
            # all faces of a cube are alike: whichever cube axis points up is "height", the other two span the top
            # face (a cube rolled onto another face is still a flat cube - but its x or y axis is now vertical)
            up = int(np.argmax(np.abs(R[2])))
            h1, h2 = (abs(rel[j]) for j in range(3) if j != up)
            just_released = self.t - self._released_t.get(i, -9.0) < 0.5
            if h1 < hs and h2 < hs and lip[2] < top_z - 0.004 and not just_released:
                self.events.append(Event(self.t, "crushed", i, f"cup {1000 * (top_z - lip[2]):.1f} mm into the part"))
                ps.done = True
            if not self.suction_on or self.held >= 0:
                continue
            upright = abs(R[2, up]) > 0.97                 # a face lies flat on top (any face)
            seal = self.p.parts.size / 2 - self.p.arm.suction_radius + 0.003   # cup must sit on one face
            touching = -0.001 < lip[2] - top_z < 0.004 and h1 < hs and h2 < hs
            if upright and touching and h1 < seal and h2 < seal:
                self._grasp(i)
            elif touching and self.t - self._no_seal_t.get(i, -9.0) > 1.0:
                # diagnostic for controllers/humans: the cup reached the cube but could not seal
                self._no_seal_t[i] = self.t
                why = "cube tilted (no face lies flat)" if not upright else \
                    f"cup {1000 * max(h1, h2):.1f} mm off the cube-top centre (seals within {1000 * seal:.1f})"
                self.events.append(Event(self.t, "no_seal", i, why))

    def _knock_check(self):
        """A cube still waiting to be picked that the arm - or the cube the arm carries - bumps, so that within 1 s
        it tips over (> 30 deg) or is shoved > 10 mm relative to the belt, is "knocked" (penalised: a real arm must
        not sweep through the parts it has not picked yet). Merely touching (e.g. the cup landing on it) is fine."""
        n = self.d.ncon
        if n:
            g1, g2 = self.d.contact.geom1[:n], self.d.contact.geom2[:n]
            held_geom = self._part_geom[self.held] if self.held >= 0 else -1
            for a, b in zip(np.concatenate([g1, g2]), np.concatenate([g2, g1])):
                i = self._geom_part.get(int(a))
                if i is None or i == self.held:
                    continue
                ps = self.parts[i]
                if not ps.active or ps.done or ps.grasped_ever or i in self._knock_pending \
                        or self.t < self._knock_cool.get(i, -1.0):
                    continue
                if int(b) in self._robot_geoms:
                    who = "the arm"
                elif int(b) == held_geom:
                    who = f"the cube the arm carries (#{self.held})"
                else:
                    continue
                x, y, _ = self.d.xpos[self._part_body[i]]
                along, across = self._belt_coords(x, y)
                self._knock_pending[i] = (self.t, who, along, across, self.belt_odo)
        for i, (t0, who, a0, c0, o0) in list(self._knock_pending.items()):
            ps = self.parts[i]
            if ps.done or ps.grasped_ever or i == self.held:   # picked meanwhile: that contact was the pick
                del self._knock_pending[i]
                continue
            R = self.d.xmat[self._part_body[i]].reshape(3, 3)
            tilt = math.degrees(math.acos(min(1.0, float(np.abs(R[2]).max()))))
            x, y, _ = self.d.xpos[self._part_body[i]]
            along, across = self._belt_coords(x, y)
            shove = math.hypot(across - c0, (along - a0) - (self.belt_odo - o0))
            if tilt > 30.0 or shove > 0.010:
                what = "tipped over" if tilt > 30.0 else f"shoved {1000 * shove:.0f} mm"
                self.events.append(Event(self.t, "knocked", i, f"{ps.color} {what} by {who}"))
                del self._knock_pending[i]
                self._knock_cool[i] = self.t + 2.0
            elif self.t - t0 > 1.0:
                del self._knock_pending[i]

    def _grasp(self, i):
        b1, b2 = self._tool, self._part_body[i]
        p1, p2 = self.d.xpos[b1], self.d.xpos[b2]
        R1 = self.d.xmat[b1].reshape(3, 3)
        q1, q2 = self.d.xquat[b1].copy(), self.d.xquat[b2].copy()
        q1inv = np.zeros(4)
        mujoco.mju_negQuat(q1inv, q1)
        qrel = np.zeros(4)
        mujoco.mju_mulQuat(qrel, q1inv, q2)
        eq = self.m.eq_data[self._weld[i]]
        eq[0:3] = 0.0
        eq[3:6] = R1.T @ (p2 - p1)
        eq[6:10] = qrel
        eq[10] = 1.0
        self.d.eq_active[self._weld[i]] = 1
        self.held = i
        self.parts[i].grasped_ever = True
        self.events.append(Event(self.t, "grasp", i))

    def _bookkeeping(self):
        hs = self.p.parts.size / 2
        for i, ps in enumerate(self.parts):
            if not ps.active or ps.done or i == self.held:
                continue
            x, y, z = self.d.xpos[self._part_body[i]]
            v = np.linalg.norm(self.d.qvel[self._part_v[i]:self._part_v[i] + 3])
            if v >= 0.01:
                self._rest_t.pop(i, None)
                continue
            bin_hit = None
            for name, (bx, by) in self.p.bins.positions.items():
                if abs(x - bx) < self.p.bins.size / 2 and abs(y - by) < self.p.bins.size / 2:
                    bin_hit = name
            # resting on the table / a tray floor, or - after 0.3 s at rest - on top of other cubes or leaning on
            # a wall inside a tray (a delivered cube is delivered even if it did not land flat)
            stacked = bin_hit and z < 0.08 and self.t - self._rest_t.setdefault(i, self.t) > 0.3
            if z < hs + 0.004 or stacked:
                if bin_hit == ps.color:
                    kind = "delivered"
                elif bin_hit:
                    kind = "wrong_bin"
                else:
                    kind = "fell_off_belt" if not ps.grasped_ever else "dropped"
                up = f" (resting {1000 * z:.0f} mm up)" if z >= hs + 0.004 else ""
                self.events.append(Event(self.t, kind, i, f"{ps.color} -> {bin_hit or 'table'}{up}"))
                ps.done = True

    def run_until_idle(self, timeout=30.0):
        end = self.t + timeout
        while self.busy and self.t < end and not self.alarm:
            self.step(0.01)
        return not self.busy

    # ------------------------------------------------------------------ sensing
    def part_states(self):
        """Ground truth (for evaluation only - controllers must use the camera)."""
        out = []
        for i, ps in enumerate(self.parts):
            if ps.active and not ps.done:
                out.append({"id": i, "color": ps.color, "pos": self.d.xpos[self._part_body[i]].copy(),
                            "held": i == self.held})
        return out

    def camera(self, depth=True, camera="d435i_color"):
        """D435i-like colour (uint8 HxWx3, rgb8) and aligned depth (uint16 mm, 0 = no data)."""
        if self._renderer is None:
            os.environ.setdefault("MUJOCO_GL", "egl")
            c = self.p.camera
            self._renderer = mujoco.Renderer(self.m, c.height, c.width)
        r = self._renderer
        r.update_scene(self.d, camera)
        rgb = r.render().copy()
        if self.color_mix is not None and camera == "d435i_color":
            # camera colour response (white balance / gain / saturation): out = M @ [r, g, b, 255]
            M = np.asarray(self.color_mix, float)
            rgb = np.clip(rgb.astype(np.float32) @ M[:, :3].T.astype(np.float32) + 255.0 * M[:, 3].astype(np.float32),
                          0, 255).astype(np.uint8)
        if not depth:
            return rgb, None
        r.enable_depth_rendering()
        r.update_scene(self.d, camera)
        z = r.render().copy()
        r.disable_depth_rendering()
        c = self.p.camera
        # sensor noise is a function of (episode seed, cell time) only: the same controller on the same episode
        # sees the same depth, and noise draws never shift the episode's scenario random stream (self.rng)
        rng = np.random.default_rng([abs(self.seed), int(round(self.t / self.m.opt.timestep)), 435])
        z = d435_depth_artifacts(z, c, rng)
        valid = z > 0
        z = z + rng.normal(0.0, 1.0, z.shape) * c.depth_noise_at_1m * z * z
        z[~valid | (z < c.depth_min) | (rng.random(z.shape) < c.depth_hole_prob)] = 0.0
        return rgb, np.clip(z * 1000.0, 0, 65535).astype(np.uint16)

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
