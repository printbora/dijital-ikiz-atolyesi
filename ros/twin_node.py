#!/usr/bin/env python3
"""ROS 2 face of the digital twin: the same interfaces as magician_ros2 + realsense2_camera, plus the conveyor.

Client code written against this node runs unchanged on the real Dobot (magician_ros2) and D435i
(realsense2_camera); only the conveyor topics are new (to be added to the real driver).

  magician_ros2 (same names/types):
    action  PTP_action                      dobot_msgs/action/PointToPoint   (goal rejected if invalid)
    service dobot_PTP_validation_service    dobot_msgs/srv/EvaluatePTPTrajectory
    service dobot_suction_cup_service       dobot_msgs/srv/SuctionCupControl
    service dobot_gripper_service           dobot_msgs/srv/GripperControl    (refused: suction cup mounted)
    service dobot_homing_service            dobot_msgs/srv/ExecuteHomingProcedure
    topics  dobot_joint_states, joint_states (URDF convention), dobot_TCP, dobot_pose_raw, TF magician_base_link->TCP
  realsense2_camera (ROS 2 wrapper 4.x names):
    /camera/camera/color/image_raw (rgb8), /camera/camera/color/camera_info,
    /camera/camera/aligned_depth_to_color/image_raw (16UC1 mm), /camera/camera/aligned_depth_to_color/camera_info
    TF magician_base_link -> camera_color_optical_frame (in the twin: exact; on the real setup: hand-eye calibration)
  conveyor (new):
    /dobot_conveyor/cmd_speed  std_msgs/Float64 (m/s, sign = direction)   /dobot_conveyor/speed  std_msgs/Float64
  sim:
    /clock (use_sim_time), /twin/events std_msgs/String (JSON, evaluation only), /twin/reset std_srvs/Trigger

  source /opt/ros/humble/setup.bash && source <magician_ros2 çalışma alanı>/install/setup.bash   # dobot_msgs için
  ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 MUJOCO_GL=egl python3 ros/twin_node.py --parts 6 --seed 1
"""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from dobot_msgs.action import PointToPoint
from dobot_msgs.srv import EvaluatePTPTrajectory, ExecuteHomingProcedure, GripperControl, SuctionCupControl
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dobot_twin import kinematics as K  # noqa: E402
from dobot_twin.sim import DobotTwin  # noqa: E402


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def rotmat_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class TwinNode(Node):
    def __init__(self, a):
        super().__init__("dobot_twin")
        self.a = a
        self.tw = DobotTwin()
        self.lock = threading.RLock()
        self._reset_scenario()
        cb = ReentrantCallbackGroup()
        self._ptp = ActionServer(self, PointToPoint, "PTP_action", execute_callback=self._execute,
                                 goal_callback=self._goal_cb, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                 callback_group=cb)
        self.create_service(EvaluatePTPTrajectory, "dobot_PTP_validation_service", self._validate, callback_group=cb)
        self.create_service(SuctionCupControl, "dobot_suction_cup_service", self._suction, callback_group=cb)
        self.create_service(GripperControl, "dobot_gripper_service", self._gripper, callback_group=cb)
        self.create_service(ExecuteHomingProcedure, "dobot_homing_service", self._homing, callback_group=cb)
        self.create_service(Trigger, "twin/reset", self._reset_srv, callback_group=cb)
        self.create_subscription(Float64, "dobot_conveyor/cmd_speed", self._belt_cmd, 10, callback_group=cb)
        self.pub_js = self.create_publisher(JointState, "dobot_joint_states", 10)
        self.pub_js_rviz = self.create_publisher(JointState, "joint_states", 10)
        self.pub_tcp = self.create_publisher(PoseStamped, "dobot_TCP", 10)
        self.pub_raw = self.create_publisher(Float64MultiArray, "dobot_pose_raw", 10)
        self.pub_belt = self.create_publisher(Float64, "dobot_conveyor/speed", 10)
        self.pub_events = self.create_publisher(String, "twin/events", 50)
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_rgb = self.create_publisher(Image, "/camera/camera/color/image_raw", 5)
        self.pub_rgb_info = self.create_publisher(CameraInfo, "/camera/camera/color/camera_info", 5)
        self.pub_depth = self.create_publisher(Image, "/camera/camera/aligned_depth_to_color/image_raw", 5)
        self.pub_depth_info = self.create_publisher(CameraInfo, "/camera/camera/aligned_depth_to_color/camera_info", 5)
        self.tfb = TransformBroadcaster(self)
        self.stfb = StaticTransformBroadcaster(self)
        self._publish_camera_extrinsics()
        self._n_events = 0
        self._next_cam = 0.0
        self._next_state = 0.0
        self._stop = False
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f"dobot twin up: {a.parts} parts, seed {a.seed}, realtime x{a.rate}")

    # ------------------------------------------------------------ scenario
    def _reset_scenario(self):
        with self.lock:
            self.tw.reset(self.a.seed)
            if self.a.parts:
                self.tw.schedule_parts(self.a.parts, period=(self.a.period_min, self.a.period_max))
            self._n_events = 0

    def _reset_srv(self, req, res):
        self._reset_scenario()
        res.success, res.message = True, "twin reset"
        return res

    # ------------------------------------------------------------ magician_ros2 surface
    def _validate(self, req, res):
        with self.lock:
            ok, msg = self.tw.validate(int(req.motion_type), list(req.target))
        res.is_valid, res.message = bool(ok), msg
        return res

    def _goal_cb(self, goal):
        with self.lock:
            ok, msg = self.tw.validate(int(goal.motion_type), list(goal.target_pose))
        if not ok:
            self.get_logger().warn(f"PTP goal rejected: {msg}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, gh):
        g = gh.request
        with self.lock:
            ok, msg = self.tw.ptp(int(g.motion_type), list(g.target_pose), g.velocity_ratio, g.acceleration_ratio)
        if not ok:
            gh.abort()
            return PointToPoint.Result()
        fb = PointToPoint.Feedback()
        while rclpy.ok():
            with self.lock:
                busy, alarm, pose = self.tw.busy, self.tw.alarm, self.tw.pose()
            if gh.is_cancel_requested:
                gh.canceled()
                break
            if alarm:
                gh.abort()
                break
            fb.current_pose = [float(v) for v in pose]
            gh.publish_feedback(fb)
            if not busy:
                gh.succeed()
                break
            time.sleep(0.02)
        res = PointToPoint.Result()
        res.achieved_pose = [float(v) for v in self.tw.pose()]
        return res

    def _suction(self, req, res):
        with self.lock:
            self.tw.suction(bool(req.enable_suction))
        res.success, res.message = True, f"suction {'on' if req.enable_suction else 'off'}"
        return res

    def _gripper(self, req, res):
        res.success, res.message = False, "suction cup is mounted on the twin (no gripper)"
        return res

    def _homing(self, req, res):
        with self.lock:
            self.tw.ptp(4, list(self.tw.p.arm.home_deg))
            self.tw.alarm = ""
        res.success, res.instruction = True, "twin: moved to home angles"
        return res

    def _belt_cmd(self, msg):
        with self.lock:
            self.tw.conveyor(msg.data)

    # ------------------------------------------------------------ loop
    def _stamp(self):
        t = self.tw.t
        return Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def _loop(self):
        dt = 0.01
        wall0, sim0 = time.monotonic(), self.tw.t
        while not self._stop and rclpy.ok():
            with self.lock:
                self.tw.step(dt)
                st = self._stamp()
                self.pub_clock.publish(Clock(clock=st))
                if self.tw.t >= self._next_state:
                    self._next_state = self.tw.t + 0.05          # 20 Hz like dobot_state_updater
                    self._publish_state(st)
                if self.tw.t >= self._next_cam:
                    self._next_cam = self.tw.t + 1.0 / self.tw.p.camera.fps
                    rgb, depth = self.tw.camera(depth=True)
                    self._publish_camera(st, rgb, depth)
                for e in self.tw.events[self._n_events:]:
                    self.pub_events.publish(String(data=json.dumps(
                        {"t": round(e.t, 3), "kind": e.kind, "part": e.part, "info": e.info})))
                self._n_events = len(self.tw.events)
            if self.a.rate > 0:
                lag = (self.tw.t - sim0) / self.a.rate - (time.monotonic() - wall0)
                if lag > 0:
                    time.sleep(lag)

    def _publish_state(self, st):
        j = self.tw.joints
        x, y, z, r = self.tw.pose()
        js = JointState()
        js.header.stamp = st
        js.name = ["magician_joint_1", "magician_joint_2", "magician_joint_3", "magician_joint_4",
                   "magician_joint_prismatic_l"]
        js.position = [*K.urdf_joint_positions(j), 0.0]
        self.pub_js_rviz.publish(js)
        js2 = JointState(header=js.header, name=js.name)
        js2.position = [math.radians(v) for v in j] + [0.0]     # Dobot convention (J3 absolute)
        self.pub_js.publish(js2)
        self.pub_raw.publish(Float64MultiArray(data=[x / 1000, y / 1000, z / 1000, r]))
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = st, "magician_base_link"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x / 1000, y / 1000, z / 1000
        q = quat_from_yaw(math.radians(r))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        self.pub_tcp.publish(ps)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = st, "magician_base_link", "TCP"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x / 1000, y / 1000, z / 1000
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tfb.sendTransform(t)
        self.pub_belt.publish(Float64(data=float(self.tw.belt_speed)))

    def _camera_info(self, st, frame):
        c = self.tw.p.camera
        ci = CameraInfo()
        ci.header.stamp, ci.header.frame_id = st, frame
        ci.width, ci.height = c.width, c.height
        ci.distortion_model = "plumb_bob"
        ci.d = [0.0] * 5
        ci.k = [c.fx, 0.0, c.cx, 0.0, c.fy, c.cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [c.fx, 0.0, c.cx, 0.0, 0.0, c.fy, c.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return ci

    def _publish_camera(self, st, rgb, depth):
        frame = "camera_color_optical_frame"
        im = Image()
        im.header.stamp, im.header.frame_id = st, frame
        im.height, im.width = rgb.shape[:2]
        im.encoding, im.step = "rgb8", rgb.shape[1] * 3
        im.data = rgb.tobytes()
        self.pub_rgb.publish(im)
        self.pub_rgb_info.publish(self._camera_info(st, frame))
        dm = Image()
        dm.header.stamp, dm.header.frame_id = st, frame
        dm.height, dm.width = depth.shape
        dm.encoding, dm.step = "16UC1", depth.shape[1] * 2
        dm.data = depth.tobytes()
        self.pub_depth.publish(dm)
        self.pub_depth_info.publish(self._camera_info(st, frame))

    def _publish_camera_extrinsics(self):
        """magician_base_link -> camera_color_optical_frame (optical: x right, y down, z forward)."""
        m, d = self.tw.m, self.tw.d
        cid = m.camera("d435i_color").id
        pos = d.cam_xpos[cid].copy()
        R = d.cam_xmat[cid].reshape(3, 3).copy()                 # MuJoCo camera: x right, y up, looks along -z
        R_opt = R @ np.diag([1.0, -1.0, -1.0])                    # -> optical convention
        t = TransformStamped()
        t.header.stamp = self._stamp()
        t.header.frame_id, t.child_frame_id = "magician_base_link", "camera_color_optical_frame"
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2] - self.tw.p.arm.base_height)
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = rotmat_to_quat(R_opt)
        self.stfb.sendTransform(t)

    def destroy_node(self):
        self._stop = True
        self._thread.join(timeout=2)
        self.tw.close()
        super().destroy_node()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rate", type=float, default=1.0, help="sim speed vs wall clock (0 = as fast as possible)")
    ap.add_argument("--period-min", type=float, default=3.0)
    ap.add_argument("--period-max", type=float, default=6.0)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = TwinNode(a)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
