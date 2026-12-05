"""Dobot Magician kinematics in the Dobot convention, matching magician_ros2.

Dobot convention (what the firmware, DobotStudio and magician_ros2 speak):
  J1 base yaw, J2 rear-arm angle from vertical (forward +), J3 forearm angle below horizontal (ABSOLUTE, not
  relative to J2), J4 end-effector yaw; pose = (x, y, z, r) in mm / deg relative to magician_base_link
  (z=0 at the J2 axis), r = J1 + J4. The reported point is the wrist + firmware tool bias. magician_ros2 sets
  the bias to zero at bringup, so over ROS the pose is the WRIST: the suction cup axis is `wrist_to_j4`
  (60 mm) further out radially and its lip `suction_drop` below. Use cup_to_reported() to aim the cup.
URDF / joint_states convention: joint_3 = J3 - J2 (relative), mimic joints keep the tool level.
"""
from __future__ import annotations

import math

from .params import ArmParams


def fk_deg(j, p: ArmParams = ArmParams()):
    """(J1..J4 deg) -> (x, y, z, r) mm/deg in magician_base_link, reported (J4 mount) point."""
    j1, j2, j3, j4 = (math.radians(a) for a in j[:4])
    rho = p.rear_arm * math.sin(j2) + p.forearm * math.cos(j3) + p.tool_bias[0]
    z = p.rear_arm * math.cos(j2) - p.forearm * math.sin(j3) + p.tool_bias[2]
    return (rho * math.cos(j1) * 1000, rho * math.sin(j1) * 1000, z * 1000, math.degrees(j1 + j4))


def ik_deg(pose, p: ArmParams = ArmParams()):
    """(x, y, z, r) mm/deg -> (J1..J4 deg), or None if the point is geometrically unreachable."""
    x, y, z, r = pose[0] / 1000, pose[1] / 1000, pose[2] / 1000, pose[3]
    j1 = math.atan2(y, x)
    rho = math.hypot(x, y) - p.tool_bias[0]
    z = z - p.tool_bias[2]
    d = math.hypot(rho, z)
    if d < 1e-6 or d > p.rear_arm + p.forearm or d < abs(p.rear_arm - p.forearm):
        return None
    c = (p.rear_arm ** 2 + d ** 2 - p.forearm ** 2) / (2 * p.rear_arm * d)
    j2 = math.atan2(rho, z) - math.acos(max(-1.0, min(1.0, c)))
    j3 = math.atan2(p.rear_arm * math.cos(j2) - z, rho - p.rear_arm * math.sin(j2))
    j1d = math.degrees(j1)
    return (j1d, math.degrees(j2), math.degrees(j3), r - j1d)


def joints_ok(j, p: ArmParams = ArmParams()):
    """Same rule set as magician_ros2 trajectory_validator_server (cartesian variant): (ok, reason)."""
    j1, j2, j3, j4 = j
    j3_min = p.j3[0] + max(0.0, j2 - p.j3_coupling_start)
    if not p.j1[0] < j1 < p.j1[1]:
        return False, f"J1 {j1:.1f} outside {p.j1}"
    if not p.j2[0] < j2 < p.j2[1]:
        return False, f"J2 {j2:.1f} outside {p.j2}"
    if not j3_min < j3 < p.j3[1]:
        return False, f"J3 {j3:.1f} outside ({j3_min:.1f}, {p.j3[1]})"
    if not p.j4[0] < j4 < p.j4[1]:
        return False, f"J4 {j4:.1f} outside {p.j4}"
    return True, "ok"


def urdf_joint_positions(j):
    """Dobot-convention degrees -> URDF joint_states radians (magician_joint_1..4)."""
    j1, j2, j3, j4 = j
    return [math.radians(j1), math.radians(j2), math.radians(j3 - j2), math.radians(j4)]


def cup_to_reported(cup_xyz_m, r_deg=0.0, p: ArmParams = ArmParams()):
    """Where to send the (reported) pose so the suction cup LIP ends up at cup_xyz_m (base_link frame, metres).
    The cup axis sits wrist_to_j4 radially outside the wrist; its lip suction_drop below the J4 mount."""
    x, y, z = cup_xyz_m
    rho = math.hypot(x, y)
    k = (rho - p.wrist_to_j4 + p.tool_bias[0]) / rho if rho > 1e-9 else 0.0
    return (x * k * 1000, y * k * 1000, (z + p.suction_drop + p.tool_bias[2]) * 1000, r_deg)


def reported_to_cup(pose, p: ArmParams = ArmParams()):
    """Inverse of cup_to_reported: reported (x, y, z) mm -> cup lip position in metres."""
    x, y, z = pose[0] / 1000, pose[1] / 1000, pose[2] / 1000
    rho = math.hypot(x, y)
    k = (rho - p.tool_bias[0] + p.wrist_to_j4) / rho if rho > 1e-9 else 0.0
    return (x * k, y * k, z - p.tool_bias[2] - p.suction_drop)
