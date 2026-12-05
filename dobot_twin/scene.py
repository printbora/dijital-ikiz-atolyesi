"""Builds the MuJoCo scene (MJCF) of the Dobot Magician + conveyor + D435i + parts + bins from TwinParams."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from .params import TwinParams

MESH_DIR = Path(__file__).resolve().parents[1] / "assets" / "meshes"
PP_SIGN = (-1.0, -1.0)  # principalpixel offset signs (MuJoCo image axes vs the pinhole K), checked in tests
PARK_X = 2.0          # parts that are not in play wait here, far outside the camera view


def _look_at_xyaxes(pos, target, right):
    """MuJoCo camera looks along its -z axis; return 'xyaxes' so it looks from pos to target with the given
    world direction pointing right in the image."""
    f = np.asarray(target, float) - np.asarray(pos, float)
    f /= np.linalg.norm(f)
    x = np.asarray(right, float) - np.dot(right, f) * f
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return " ".join(f"{v:.6f}" for v in (*x, *y))


def build_mjcf(p: TwinParams) -> str:
    a, cv, cam, pr, bn = p.arm, p.conveyor, p.camera, p.parts, p.bins
    belt_top = cv.height
    cx, cy = cv.center
    yaw = math.atan2(-cv.direction[0], cv.direction[1])     # rotates local +y onto the travel direction
    rgb = lambda c: f"{c[0]} {c[1]} {c[2]} 1"  # noqa: E731
    # conveyor orientation: yaw about z, then (twin v2) roll about the belt's own travel axis (local +y)
    hy, ht = yaw / 2, math.radians(getattr(cv, "tilt_deg", 0.0)) / 2
    qz = (math.cos(hy), 0.0, 0.0, math.sin(hy))
    qy = (math.cos(ht), 0.0, math.sin(ht), 0.0)
    conv_quat = " ".join(f"{v:.8f}" for v in (
        qz[0] * qy[0] - qz[3] * qy[3] * 0 - qz[1] * qy[1] - qz[2] * qy[2],
        qz[0] * qy[1] + qz[1] * qy[0] + qz[2] * qy[3] - qz[3] * qy[2],
        qz[0] * qy[2] - qz[1] * qy[3] + qz[2] * qy[0] + qz[3] * qy[1],
        qz[0] * qy[3] + qz[1] * qy[2] - qz[2] * qy[1] + qz[3] * qy[0]))
    mk = getattr(p, "marker", None) or {}
    marker_xml = ""
    if mk:
        h = mk.get("half", (0.010, 0.010, 0.002))
        mz = mk["height_above_lip"] - a.suction_drop - h[2]
        c = mk.get("rgba", (0.95, 0.25, 0.80, 1.0))
        marker_xml = (f'\n                  <geom name="marker" type="box" size="{h[0]} {h[1]} {h[2]}" pos="0 0 {mz:.5f}" '
                      f'rgba="{c[0]} {c[1]} {c[2]} {c[3]}" contype="0" conaffinity="0" group="1"/>')
    statics_xml = "".join(
        f'\n    <geom name="static_{i}" type="box" size="{o["half"][0]} {o["half"][1]} {o["half"][2]}" '
        f'pos="{o["pos"][0]} {o["pos"][1]} {o["pos"][2]}" rgba="{o["rgba"][0]} {o["rgba"][1]} {o["rgba"][2]} {o["rgba"][3]}" '
        f'contype="0" conaffinity="0" group="1"/>' for i, o in enumerate(getattr(p, "statics", None) or []))

    bins_xml = []
    for name, (bx, by) in bn.positions.items():
        h, w, s = 0.02, bn.wall, bn.size
        col = rgb(pr.colors[name])
        bins_xml.append(f"""
    <body name="bin_{name}" pos="{bx} {by} 0">
      <geom type="box" size="{s/2} {s/2} 0.002" pos="0 0 0.002" rgba="0.8 0.8 0.8 1" class="static"/>
      <geom type="box" size="{s/2} {w/2} {h/2}" pos="0 {s/2} {h/2}" rgba="{col}" class="static"/>
      <geom type="box" size="{s/2} {w/2} {h/2}" pos="0 {-s/2} {h/2}" rgba="{col}" class="static"/>
      <geom type="box" size="{w/2} {s/2} {h/2}" pos="{s/2} 0 {h/2}" rgba="{col}" class="static"/>
      <geom type="box" size="{w/2} {s/2} {h/2}" pos="{-s/2} 0 {h/2}" rgba="{col}" class="static"/>
    </body>""")

    parts_xml, welds = [], []
    hs = pr.size / 2
    for i in range(pr.max_parts):
        parts_xml.append(f"""
    <body name="part_{i}" pos="{PARK_X + 0.1 * i} 0 {hs}">
      <freejoint name="part_{i}"/>
      <geom name="part_{i}" type="box" size="{hs} {hs} {hs}" mass="{pr.mass}" rgba="0.5 0.5 0.5 1" class="part"/>
    </body>""")
        welds.append(f'<weld name="suck_{i}" body1="tool" body2="part_{i}" active="false" solref="0.004 1"/>')
        welds.append(f'<exclude body1="tool" body2="part_{i}"/>'.replace("<exclude", "<!--x").replace("/>", "-->"))

    fovy = cam.fovy_deg  # noqa: F841 (kept for reference; the camera uses the full intrinsics)
    pp_x, pp_y = PP_SIGN[0] * (cam.cx - cam.width / 2), PP_SIGN[1] * (cam.cy - cam.height / 2)
    xyaxes = _look_at_xyaxes(cam.pos, cam.look_at, cam.image_right)

    return f"""<mujoco model="dobot_conveyor_twin">
  <compiler angle="radian" meshdir="{MESH_DIR}" autolimits="true"/>
  <option timestep="{p.timestep}" cone="elliptic" impratio="10" integrator="implicitfast"/>
  <visual>
    <global offwidth="1280" offheight="960"/>
    <quality shadowsize="2048"/>
    <headlight ambient="0.22 0.22 0.22" diffuse="0.25 0.25 0.25" specular="0.05 0.05 0.05"/>
  </visual>
  <default>
    <default class="static"><geom contype="1" conaffinity="3" friction="0.9 0.01 0.001"/></default>
    <default class="part"><geom contype="1" conaffinity="3" friction="1.0 0.01 0.001" condim="4" solref="0.004 1"/></default>
    <default class="robot"><geom contype="2" conaffinity="1" rgba="0.15 0.15 0.18 1"/></default>
    <default class="robotvis"><geom contype="0" conaffinity="0" group="1" rgba="0.92 0.92 0.95 1"/></default>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.55 0.53 0.50" rgb2="0.52 0.50 0.47" width="512" height="512"/>
    <material name="table" texture="grid" texrepeat="8 8" reflectance="0.05"/>
    <mesh name="m_base" file="magicianBase.stl"/>
    <mesh name="m_l1" file="magicianLink1.stl"/>
    <mesh name="m_l2" file="magicianLink2.stl"/>
    <mesh name="m_l3" file="magicianLink3.stl"/>
    <mesh name="m_l4" file="magicianLink4.stl"/>
    <mesh name="m_cup" file="suction_cup.stl"/>
  </asset>
  <worldbody>
    <light name="sun" pos="0.3 -0.4 1.5" dir="-0.2 0.3 -1" diffuse="0.55 0.55 0.55" castshadow="true"/>
    <light name="fill" pos="-0.5 0.5 1.2" dir="0.4 -0.4 -1" diffuse="0.3 0.3 0.3" castshadow="false"/>
    <geom name="table" type="plane" size="3 3 0.01" material="table" class="static"/>

    <!-- Dobot Magician: kinematic chain = magician_ros2 URDF; driven by setting qpos (position-controlled steppers) -->
    <body name="base_link" pos="0 0 {a.base_height}">
      <geom type="mesh" mesh="m_base" class="robotvis"/>
      <geom type="cylinder" size="0.078 {a.base_height/2 - 0.005}" pos="0 0 {-a.base_height/2}" class="robot"/>
      <body name="link_1">
        <joint name="j1" type="hinge" axis="0 0 1"/>
        <geom type="mesh" mesh="m_l1" class="robotvis"/>
        <body name="link_2">
          <joint name="j2" type="hinge" axis="0 1 0"/>
          <geom type="mesh" mesh="m_l2" euler="0 -0.3490658503988659 0" class="robotvis"/>
          <geom type="capsule" fromto="0 0 0.01 0 0 {a.rear_arm - 0.01}" size="0.018" class="robot"/>
          <body name="link_3" pos="0 0 {a.rear_arm}">
            <joint name="j3" type="hinge" axis="0 1 0"/>
            <geom type="mesh" mesh="m_l3" pos="0.01645236135969491 0 -0.13399373047157848" euler="0 -0.47123889803846897 0" class="robotvis"/>
            <geom type="capsule" fromto="0.01 0 0 {a.forearm - 0.01} 0 0" size="0.016" class="robot"/>
            <body name="link_virtual" pos="{a.forearm} 0 0">
              <joint name="jm1" type="hinge" axis="0 1 0"/>
              <inertial pos="0 0 0" mass="0.001" diaginertia="1e-7 1e-7 1e-7"/>
              <body name="link_4">
                <joint name="jm2" type="hinge" axis="0 1 0"/>
                <geom type="mesh" mesh="m_l4" pos="-0.17715067840465534 0 -0.058595107267811" class="robotvis"/>
                <geom type="box" size="0.03 0.012 0.015" pos="0.03 0 0.0" class="robot"/>
                <body name="tool" pos="{a.wrist_to_j4} 0 0">
                  <joint name="j4" type="hinge" axis="0 0 1"/>
                  <geom type="mesh" mesh="m_cup" pos="-8.06784046553505e-05 0 -0.011843407267811" class="robotvis"/>
                  <geom name="cup" type="cylinder" size="{a.suction_radius} 0.004" pos="0 0 {-a.suction_drop + 0.004}" class="robot"/>
                  <site name="cup_lip" pos="0 0 {-a.suction_drop}" size="0.003" rgba="1 0 1 0.6"/>{marker_xml}
                </body>
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>

    <!-- Dobot Conveyor Belt Kit -->
    <!-- local +y = travel direction; the belt may run in any direction on the table -->
    <body name="conveyor" pos="{cx} {cy} 0" quat="{conv_quat}">
      <!-- frame ends before the belt: at the ends the belt wraps round the rollers and parts drop off -->
      <geom type="box" size="{cv.belt_width/2 - 0.005} {cv.length/2 - 0.05} {belt_top/2 - 0.003}" pos="0 0 {belt_top/2 - 0.003}" rgba="0.55 0.57 0.60 1" class="static"/>
      <geom type="box" size="0.004 {cv.length/2 - 0.03} 0.004" pos="{cv.belt_width/2 + 0.006} 0 {belt_top - 0.002}" rgba="0.92 0.92 0.92 1" class="static"/>
      <geom type="box" size="0.004 {cv.length/2 - 0.03} 0.004" pos="{-cv.belt_width/2 - 0.006} 0 {belt_top - 0.002}" rgba="0.92 0.92 0.92 1" class="static"/>
      <!-- the belt surface is a body sliding along the belt axis: its velocity is set to the belt speed and its
           position held at 0 every step, so contacts see a moving surface and friction carries the parts -->
      <body name="belt" pos="0 0 0">
        <joint name="belt" type="slide" axis="0 1 0"/>
        <geom name="belt" type="box" size="{cv.belt_width/2} {cv.length/2 - 0.02} 0.003" pos="0 0 {belt_top - 0.003}" rgba="{cv.belt_rgba[0]} {cv.belt_rgba[1]} {cv.belt_rgba[2]} 1" mass="0.5" class="static"/>
      </body>
      <geom type="cylinder" size="0.03 {cv.belt_width/2 + 0.01}" pos="0 {cv.length/2 - 0.02} {belt_top - 0.03}" euler="0 1.5708 0" rgba="0.3 0.3 0.3 1" class="static"/>
      <geom type="cylinder" size="0.03 {cv.belt_width/2 + 0.01}" pos="0 {-cv.length/2 + 0.02} {belt_top - 0.03}" euler="0 1.5708 0" rgba="0.3 0.3 0.3 1" class="static"/>
    </body>
{''.join(bins_xml)}
{statics_xml}

    <!-- Intel RealSense D435 (eye-to-hand), colour optical axis = camera -z -->
    <body name="d435i" pos="{cam.pos[0]} {cam.pos[1]} {cam.pos[2] + 0.013}">
      <geom type="box" size="0.045 0.0125 0.0125" rgba="0.2 0.2 0.22 1" contype="0" conaffinity="0" group="1"/>
    </body>
    <!-- pinhole with the real intrinsics (focal lengths AND principal point); sensorsize only sets the units -->
    <camera name="d435i_color" pos="{cam.pos[0]} {cam.pos[1]} {cam.pos[2]}" xyaxes="{xyaxes}"
            resolution="{cam.width} {cam.height}" sensorsize="{cam.width * 3e-6:.8f} {cam.height * 3e-6:.8f}"
            focalpixel="{cam.fx} {cam.fy}" principalpixel="{pp_x:.4f} {pp_y:.4f}"/>
    <camera name="overview" pos="0.75 -0.55 0.55" xyaxes="0.6 0.8 0 -0.35 0.26 0.9" fovy="50"/>
    <camera name="yakin" pos="0.56 -0.46 0.48" xyaxes="{_look_at_xyaxes((0.56, -0.46, 0.48), (0.04, 0.06, 0.10), (0.75, 0.66, 0.0))}" fovy="45"/>
{''.join(parts_xml)}
  </worldbody>
  <equality>
    {' '.join(w for w in welds if w.startswith('<weld'))}
  </equality>
  <contact>
    <exclude body1="conveyor" body2="belt"/>
    {' '.join(f'<exclude body1="tool" body2="part_{i}"/>' for i in range(pr.max_parts))}
  </contact>
</mujoco>"""
