"""ROS 2 backend of the Cell API: the real cell (magician_ros2 + realsense2_camera + conveyor topics) or the
twin's ROS face (ros/twin_node.py). A controller written against cell/api.py runs here unchanged.

  source /opt/ros/humble/setup.bash && source <magician_ros2 çalışma alanı>/install/setup.bash
  python3 -c "from cell.ros_cell import RosCell; ..."

Needs: dobot_msgs (magician_ros2, https://github.com/jkaniuka/magician_ros2), tf2_ros, the layout (CellInfo) and the tool geometry (ArmParams) of THIS cell.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np
import rclpy
from dobot_msgs.action import PointToPoint
from dobot_msgs.srv import EvaluatePTPTrajectory, SuctionCupControl
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, Float64MultiArray
from tf2_ros import Buffer, TransformListener

from dobot_twin import kinematics as K
from dobot_twin.params import TwinParams

from .api import Cell, Frame, _info_from_params

CAM = "/camera/camera"


def _quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class RosCell(Cell):
    def __init__(self, params: TwinParams | None = None, use_sim_time: bool = False, node_name: str = "cell_client"):
        self.p = params or TwinParams()
        self.info = _info_from_params(self.p, self.p.arm.base_height)
        if not rclpy.ok():
            rclpy.init()
        self.n = Node(node_name, parameter_overrides=[Parameter("use_sim_time", value=use_sim_time)])
        cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._rgb = self._depth = self._K = None
        self._pose = None
        self._belt = 0.0
        self.n.create_subscription(Image, f"{CAM}/color/image_raw", self._on_rgb, 2, callback_group=cb)
        self.n.create_subscription(Image, f"{CAM}/aligned_depth_to_color/image_raw", self._on_depth, 2, callback_group=cb)
        self.n.create_subscription(CameraInfo, f"{CAM}/color/camera_info", self._on_info, 2, callback_group=cb)
        self.n.create_subscription(Float64MultiArray, "dobot_pose_raw", self._on_pose, 10, callback_group=cb)
        self.n.create_subscription(Float64, "dobot_conveyor/speed", self._on_belt, 10, callback_group=cb)
        self._belt_pub = self.n.create_publisher(Float64, "dobot_conveyor/cmd_speed", 10)
        self._ptp = ActionClient(self.n, PointToPoint, "PTP_action", callback_group=cb)
        self._val = self.n.create_client(EvaluatePTPTrajectory, "dobot_PTP_validation_service", callback_group=cb)
        self._suc = self.n.create_client(SuctionCupControl, "dobot_suction_cup_service", callback_group=cb)
        self._tf = Buffer()
        self._tfl = TransformListener(self._tf, self.n)
        self._goal = None
        self._ex = MultiThreadedExecutor(num_threads=4)
        self._ex.add_node(self.n)
        self._spin = threading.Thread(target=self._ex.spin, daemon=True)
        self._spin.start()
        assert self._ptp.wait_for_server(15.0), "PTP_action server not found (is the driver / twin_node up?)"
        assert self._suc.wait_for_service(15.0) and self._val.wait_for_service(15.0)
        end = time.time() + 15
        while (self._rgb is None or self._depth is None or self._K is None or self._pose is None) and time.time() < end:
            time.sleep(0.05)
        assert self._rgb is not None and self._pose is not None, "no camera / robot state received"
        self._T = self._camera_tf()

    # ------------------------------------------------------------ subscriptions
    def _on_rgb(self, m):
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[..., :3]
        if m.encoding.lower().startswith("bgr"):
            img = img[..., ::-1]
        with self._lock:
            self._rgb = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.ascontiguousarray(img))

    def _on_depth(self, m):
        with self._lock:
            self._depth = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).copy()

    def _on_info(self, m):
        self._K = np.array(m.k, float).reshape(3, 3)

    def _on_pose(self, m):
        x, y, z, r = m.data
        self._pose = (x * 1000, y * 1000, z * 1000, r)

    def _on_belt(self, m):
        self._belt = m.data

    def _camera_tf(self):
        end = time.time() + 10
        while time.time() < end:
            try:
                t = self._tf.lookup_transform("magician_base_link", "camera_color_optical_frame", rclpy.time.Time())
                q, p = t.transform.rotation, t.transform.translation
                T = np.eye(4)
                T[:3, :3] = _quat_to_R(q.x, q.y, q.z, q.w)
                T[:3, 3] = [p.x, p.y, p.z]
                return T
            except Exception:  # noqa: BLE001 - static TF not there yet
                time.sleep(0.1)
        raise RuntimeError("no TF magician_base_link -> camera_color_optical_frame (hand-eye calibration missing?)")

    # ------------------------------------------------------------ Cell API
    def now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def sleep(self, dt):
        time.sleep(max(0.0, float(dt)))

    def frame(self):
        with self._lock:
            t, rgb = self._rgb
            depth = self._depth
        return Frame(t, rgb, depth, self._K.copy(), self._T.copy())

    def _cmd(self, xyz, r_deg):
        return [float(v) for v in K.cup_to_reported(tuple(xyz), r_deg, self.p.arm)]

    def _call(self, cli, req, timeout=10.0):
        f = cli.call_async(req)
        end = time.time() + timeout
        while not f.done() and time.time() < end:
            time.sleep(0.005)
        return f.result()

    def reachable(self, xyz, r_deg=0.0, linear=False):
        r = self._call(self._val, EvaluatePTPTrajectory.Request(target=self._cmd(xyz, r_deg), motion_type=2 if linear else 1))
        return bool(r and r.is_valid)

    def move(self, xyz, r_deg=0.0, linear=False, speed=1.0, wait=True):
        s = max(0.01, min(1.0, float(speed)))
        goal = PointToPoint.Goal(motion_type=2 if linear else 1, target_pose=self._cmd(xyz, r_deg),
                                 velocity_ratio=s, acceleration_ratio=s)
        f = self._ptp.send_goal_async(goal)
        end = time.time() + 10
        while not f.done() and time.time() < end:
            time.sleep(0.005)
        gh = f.result()
        if gh is None or not gh.accepted:
            return False
        self._goal = gh.get_result_async()
        if wait:
            return self.wait_idle()
        return True

    def busy(self):
        return self._goal is not None and not self._goal.done()

    def wait_idle(self, timeout=20.0):
        end = time.time() + timeout
        while self.busy() and time.time() < end:
            time.sleep(0.005)
        return not self.busy()

    def cup_position(self):
        return K.reported_to_cup(self._pose, self.p.arm)

    def suction(self, on):
        self._call(self._suc, SuctionCupControl.Request(enable_suction=bool(on)))

    def conveyor(self, speed):
        self._belt_pub.publish(Float64(data=float(speed)))

    def conveyor_speed(self):
        return self._belt

    def close(self):
        self._ex.shutdown()
        self.n.destroy_node()
