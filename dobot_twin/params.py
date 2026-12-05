"""Every number of the digital twin in one place.

Values marked MEASURE come from datasheets / the magician_ros2 URDF and must be confirmed on the real setup
(that is exactly what the "device discovery" task will do later). Units: metres, radians, seconds unless the
name says otherwise. The world frame: table surface z=0, robot root (bottom of the base) at the origin,
x forward, y left.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class ArmParams:
    # magician_ros2 dobot_description (URDF) + dobot_kinematics
    base_height: float = 0.131305      # root -> J1/J2 axis ("magician_base_link"); Dobot's z=0 plane
    rear_arm: float = 0.135            # J2 -> J3
    forearm: float = 0.147             # J3 -> wrist
    wrist_to_j4: float = 0.060         # wrist -> J4 axis (always horizontal, parallel mechanism)
    tool_bias: tuple = (0.0, 0.0, 0.0) # firmware end-effector bias; magician_ros2 bringup sets it to 0 (set_tool_null)
                                       # -> the reported pose is the WRIST (forearm end), NOT the cup
    suction_drop: float = 0.069        # MEASURE: J4 mount plane -> suction cup lip (URDF mesh: 11.8 + 57 mm)
    suction_radius: float = 0.010      # 20 mm cup
    # joint limits in Dobot convention [deg]; driver (trajectory_validator_server.py) defaults
    j1: tuple = (-125.0, 125.0)
    j2: tuple = (-5.0, 90.0)
    j3: tuple = (-15.0, 60.0)
    j4: tuple = (-150.0, 150.0)
    j3_coupling_start: float = 40.0    # J3 min rises 1:1 once J2 exceeds this (mechanical interference)
    # motion limits (Dobot PTP defaults; MEASURE the real ones)
    joint_vel_dps: float = 200.0       # SetPTPJointParams default velocity
    joint_acc_dps2: float = 200.0
    cart_vel_mps: float = 0.200        # SetPTPCoordinateParams default
    cart_acc_mps2: float = 0.200
    cmd_latency: float = 0.030         # MEASURE: USB command -> motion start
    home_deg: tuple = (0.0, 0.0, 0.0, 0.0)


@dataclass
class ConveyorParams:
    # Dobot Conveyor Belt Kit: 700 x 215 x 60 mm, effective 600 mm, max 120 mm/s, 1100 mm/s^2
    center: tuple = (0.215, 0.0)       # (x, y) of the middle of the belt centre line
    length: float = 0.700
    belt_width: float = 0.060          # MEASURE: rubber belt width (frame is 215 mm wide overall)
    frame_width: float = 0.215
    height: float = 0.060              # belt top surface above the table
    max_speed: float = 0.120
    max_acc: float = 1.100
    direction: tuple = (0.0, 1.0)      # unit vector parts travel along (world xy); the belt may be rotated
    tilt_deg: float = 0.0              # roll of the belt about its travel axis (twin v2: 0-5 deg)
    belt_rgba: tuple = (0.12, 0.12, 0.12)   # twin v2: the real camera sees the black rubber as dark cyan in sunlight


@dataclass
class CameraParams:
    # Intel RealSense D435 colour stream at 640x480 (depth aligned to colour -> same intrinsics). The FabLab unit is
    # a D435 (no IMU).
    width: int = 640
    height: int = 480
    fx: float = 615.0                  # MEASURE: read from /camera/camera/color/camera_info on the real unit
    fy: float = 615.0
    cx: float = 320.0
    cy: float = 240.0
    fps: float = 30.0
    pos: tuple = (0.215, -0.13, 0.52)  # MEASURE (hand-eye calibration): above the belt, upstream of the pick zone
    look_at: tuple = (0.215, -0.13, 0.0)
    image_right: tuple = (0.0, 1.0, 0.0)  # world direction that points right in the image (belt flows left -> right)
    depth_min: float = 0.105           # D435i minimum Z at 640x480
    depth_noise_at_1m: float = 0.002   # ~2 mm RMS at 1 m, grows with z^2
    depth_hole_prob: float = 0.002
    # D435 stereo artefacts (see sim.d435_depth_artifacts): depth is triangulated between two IR imagers 50 mm
    # apart, so (1) background just LEFT of a near object is seen by only one imager -> no depth (occlusion
    # shadow, width = fx*B*(1/z_near - 1/z_far) px), (2) the leftmost ~fx*B/z columns have no depth at all,
    # (3) at depth edges the matcher returns holes or "flying pixels" between the near and the far surface.
    # The edge band width varies frame to frame, so nothing may rely on the exact edge pixels.
    stereo_baseline: float = 0.050
    edge_jump: float = 0.006           # neighbouring depths differing more than this [m] form an edge
    edge_band_px: int = 2              # edge band half-width, drawn per frame from 1..edge_band_px
    edge_hole_prob: float = 0.45       # an edge-band pixel has no depth ...
    edge_flying_prob: float = 0.35     # ... or a random depth between the near and the far side

    @property
    def fovy_deg(self) -> float:
        return math.degrees(2 * math.atan(self.height / 2 / self.fy))


@dataclass
class PartParams:
    size: float = 0.025                # Dobot kit cubes
    mass: float = 0.010
    colors: dict = field(default_factory=lambda: {
        "red": (0.85, 0.10, 0.10), "green": (0.10, 0.70, 0.20), "blue": (0.10, 0.25, 0.85),
        "yellow": (0.95, 0.85, 0.10)})
    max_parts: int = 8


@dataclass
class BinParams:
    # drop-off trays on the table, one per colour (reachable, away from the belt)
    size: float = 0.07
    wall: float = 0.012
    positions: dict = field(default_factory=lambda: {
        "red": (0.02, 0.215), "green": (0.10, 0.215), "blue": (0.02, -0.215), "yellow": (0.10, -0.215)})


@dataclass
class TwinParams:
    arm: ArmParams = field(default_factory=ArmParams)
    conveyor: ConveyorParams = field(default_factory=ConveyorParams)
    camera: CameraParams = field(default_factory=CameraParams)
    parts: PartParams = field(default_factory=PartParams)
    bins: BinParams = field(default_factory=BinParams)
    timestep: float = 0.002
    # twin v2 scene extras (defaults = none): end-effector marker {"height_above_lip", "half", "rgba"} and static
    # coloured objects on the table [{"pos": (x, y, z), "half": (hx, hy, hz), "rgba": (r, g, b, a)}]
    marker: dict = field(default_factory=dict)
    statics: list = field(default_factory=list)

    @classmethod
    def fablab(cls) -> "TwinParams":
        """The real FabLab Gaziantep cell as measured on 2026-09-27 (hand-guided
        camera-arm calibration, rms 2.3 mm; belt axis and width from the camera's belt-plane pixels and the white
        side rails). World xy = magician_base_link xy (the robot stands at the origin), world z = base z + 0.1313.
        The belt runs diagonally past the robot: parts travel from the motor end towards the arm."""
        p = cls()
        p.arm.wrist_to_j4 = 0.06175                     # measured cup radial offset (camera-arm calibration)
        d = (-0.899, -0.438)                            # travel direction: belt axis at 26 deg, towards the arm
        p.conveyor.direction = d
        p.conveyor.center = (-0.0485, 0.1556)           # motor-end roller seen at 110 mm along the axis -> centre
        p.conveyor.belt_width = 0.100                   # dark rubber between the white rails (~109 mm apart)
        p.conveyor.frame_width = 0.125
        c = p.camera
        c.fx, c.fy, c.cx, c.cy = 606.885, 605.560, 330.742, 241.811     # /camera/camera/color/camera_info
        c.pos = (0.2037, 0.2184, 0.5527)                # calibrated, 0.49 m above the belt, looking down
        c.look_at = (0.1582, 0.1699, 0.0572)
        c.image_right = (0.014, 0.995, -0.099)
        # trays on the table on the free side of the robot (front / right), 0.2 m out, off the belt
        p.bins.positions = {"red": (0.193, 0.052), "green": (0.193, -0.052), "blue": (0.141, -0.141),
                            "yellow": (0.052, -0.193)}
        return p
