#!/usr/bin/env python3
"""Multimode waypoint dispatcher: the single /navigate_to_pose entry point.

Behaviour summary
-----------------
A new goal is classified from the current map -> base_footprint pose:

  d > 1.0 m                       far leg: optional start-up spin (>60 deg),
                                  then Nav2 Ackermann tracking (0x01).
  0.03 < d <= 1.0, |dyaw| <= 3deg near leg: crab translation (0x02).
  0.03 < d <= 1.0, |dyaw| >  3deg near leg: spin first (0x04), then crab.
  d <= 0.03 m                     yaw-only: spin if needed (0x04).

Near legs first check the direct crab sweep on the local costmap.  When the
direct path is blocked (e.g. a pillar between the robot and a < 1 m goal)
the leg is handed once to the existing Nav2 Ackermann planner/detour path
instead of failing immediately.  In-place rotations still use the existing
footprint rotation sweep in _rotate_to().

Far legs hand over to the same terminal routine as near legs when Nav2 reports
success or one of the takeover events fires.  The terminal routine fixes yaw
first, then XY, re-measures after every action and only reports SUCCEEDED when
XY <= 3 cm and |dyaw| <= 3 deg, with at most one rotation and two crab moves.

The dispatcher owns /cmd_vel.  Nav2's own action server is remapped to
/internal_navigate_to_pose and its velocity output arrives on /nav2_cmd_vel.
"""

import csv
import math
import os
import time
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt8
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

MODE_ACKERMANN = 0x01
MODE_CRAB = 0x02
MODE_SPIN = 0x04
MODE_NAMES = {
    MODE_ACKERMANN: "0x01 ACKERMANN",
    MODE_CRAB: "0x02 CRAB",
    MODE_SPIN: "0x04 SPIN",
}

WHEELS = {
    "front_left": (0.24, 0.19),
    "front_right": (0.24, -0.19),
    "rear_left": (-0.24, 0.19),
    "rear_right": (-0.24, -0.19),
}
WHEEL_ORDER = ["front_left", "front_right", "rear_left", "rear_right"]


# Measured collision envelope from the Gazebo model (URDF collision geometry):
# body box 0.73 x 0.28 m plus four wheel collision spheres r = 0.1015 m at
# (+-0.24, +-0.19) -> x half 0.365 m (body), y half 0.2915 m (wheel spheres).
FOOTPRINT_HALF_X = 0.370
FOOTPRINT_HALF_Y = 0.2915


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def clamp(value, low, high):
    return max(low, min(high, value))


class LegRecorder:
    """CSV trace of one leg, used for the acceptance report."""

    HEADER = [
        "t_wall", "phase", "mode", "cmd_vx", "cmd_vy", "cmd_wz",
        "meas_speed", "meas_wz", "fl_deg", "fr_deg", "rl_deg", "rr_deg",
        "x", "y", "yaw", "dist", "dyaw_deg",
    ]

    def __init__(self, path):
        self.path = path
        self._file = open(path, "w", newline="")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._last = 0.0

    def row(self, now, phase, mode, cmd, motion, wheels, pose, dist, dyaw):
        if now - self._last < 0.1:
            return
        self._last = now
        self._writer.writerow([
            f"{time.time():.3f}", phase, f"0x{mode:02X}",
            f"{cmd[0]:.4f}", f"{cmd[1]:.4f}", f"{cmd[2]:.4f}",
            f"{motion[0]:.4f}", f"{motion[1]:.4f}",
            f"{wheels[0]:.2f}", f"{wheels[1]:.2f}",
            f"{wheels[2]:.2f}", f"{wheels[3]:.2f}",
            f"{pose[0]:.4f}", f"{pose[1]:.4f}", f"{pose[2]:.4f}",
            f"{dist:.4f}", f"{math.degrees(dyaw):.2f}",
        ])
        self._file.flush()

    def close(self):
        self._file.close()


class MultimodeDispatcher(Node):
    def __init__(self):
        super().__init__(
            "multimode_dispatcher",
            parameter_overrides=[rclpy.parameter.Parameter(
                "use_sim_time", rclpy.parameter.Parameter.Type.BOOL, True)])

        # ---- tunables ----------------------------------------------------
        self.far_dist = self._param("far_dist", 1.0)
        self.pos_tol = self._param("pos_tol", 0.03)
        self.yaw_tol = math.radians(self._param("yaw_tol_deg", 3.0))
        self.start_align = math.radians(self._param("start_align_deg", 60.0))
        self.start_handoff = math.radians(
            self._param("start_handoff_deg", 10.0))
        self.start_lookahead = self._param("start_lookahead", 1.5)
        self.min_turning_radius = self._param("min_turning_radius", 0.50)
        self.ack_vx_max = self._param("ack_vx_max", 0.40)
        self.spin_min = self._param("spin_min", 0.05)
        self.spin_max = self._param("spin_max", 0.20)
        self.spin_deadband = math.radians(self._param("spin_deadband_deg", 0.6))
        self.crab_min = self._param("crab_min", 0.02)
        self.crab_max = self._param("crab_max", 0.05)
        self.crab_gain = self._param("crab_gain", 0.8)
        # Stop within 2 cm (final acceptance is 3 cm).  A tighter 1.2 cm gate
        # made the min-speed crab oscillate around the target for minutes on a
        # slow/loaded simulation until the timeout expired.
        self.crab_stop = self._param("crab_stop_dist", 0.020)
        self.steer_tol = self._param("steer_tolerance", 0.06)
        self.steer_wait = self._param("steer_wait_timeout", 10.0)
        self.takeover_mid = self._param("takeover_dist_mid", 0.10)
        self.low_cmd_vx = self._param("low_cmd_vx", 0.006)
        self.deadband_vx = self._param("chassis_deadband_vx", 0.010)
        self.deadband_wz = self._param("chassis_deadband_wz", 0.020)
        self.stop_speed_eps = self._param("stop_speed_eps", 0.015)
        self.stop_wz_eps = self._param("stop_wz_eps", 0.040)
        self.settle_time = self._param("settle_time", 0.4)
        self.deadband_settle = self._param("deadband_settle_time", 1.0)
        self.max_spins = int(self._param("terminal_max_rotations", 1))
        self.max_crabs = int(self._param("terminal_max_crab_moves", 2))
        self.terminal_timeout = self._param("terminal_timeout", 240.0)
        self.tf_start_timeout = self._param("tf_start_timeout", 10.0)
        self.tf_recovery_timeout = self._param("tf_recovery_timeout", 30.0)
        self.tf_max_age = self._param("tf_max_age", 1.0)
        log_dir = self.declare_parameter(
            "log_dir", "/tmp/airy_dispatch").value

        # ---- state --------------------------------------------------------
        self.mode = MODE_ACKERMANN
        self.target = None
        self.phase = "idle"
        self.leg_index = 0
        self.goal_active = False
        self.cancel_requested = False
        self.cmd = (0.0, 0.0, 0.0)
        self.mode_log = []
        self._nav_cmd = None
        self._nav_cmd_time = 0.0
        self._nav_handle = None
        self._nav_result = None
        self._joint_angles = {}
        self._joint_time = 0.0
        self._costmap = None
        self._costmap_time = 0.0
        self._history = deque(maxlen=60)
        self._recorder = None
        self._rec_time = 0.0
        self._leg_start = 0.0
        self._last_feedback = 0.0
        self._last_nudge = 0.0
        os.makedirs(log_dir, exist_ok=True)
        self.log_dir = log_dir

        # ---- ROS interfaces ----------------------------------------------
        self.group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.mode_pub = self.create_publisher(
            UInt8, "/motion_mode",
            QoSProfile(depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.state_pub = self.create_publisher(String, "/dispatch_state", 10)

        self.create_subscription(Twist, "/nav2_cmd_vel", self._nav_cmd_cb, 10,
                                 callback_group=self.group)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 10,
                                 callback_group=self.group)
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self._costmap_cb,
            QoSProfile(depth=1,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self.group)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.action_server = ActionServer(
            self, NavigateToPose, "/navigate_to_pose",
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.group)
        self.nav_client = ActionClient(
            self, NavigateToPose, "/internal_navigate_to_pose",
            callback_group=self.group)
        self.plan_client = ActionClient(
            self, ComputePathToPose, "/compute_path_to_pose",
            callback_group=self.group)
        self.nomotion_client = self.create_client(
            Empty, "/request_nomotion_update", callback_group=self.group)

        self.create_timer(1.0, self._publish_mode, callback_group=self.group)
        self.mode_pub.publish(UInt8(data=self.mode))
        self.get_logger().info(
            "multimode dispatcher ready on /navigate_to_pose "
            f"(far>{self.far_dist:.2f} m, R_min {self.min_turning_radius:.2f} m, "
            f"spin {self.spin_min:.2f}-{self.spin_max:.2f} rad/s)")

    def _param(self, name, default):
        return float(self.declare_parameter(name, default).value)

    # ------------------------------------------------------------- callbacks
    def _nav_cmd_cb(self, msg):
        self._nav_cmd = msg
        self._nav_cmd_time = time.monotonic()

    def _joint_cb(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name.endswith("_wheel_steer_joint"):
                wheel = name[:-len("_wheel_steer_joint")]
                if wheel in WHEELS:
                    self._joint_angles[wheel] = float(position)
        self._joint_time = time.monotonic()

    def _costmap_cb(self, msg):
        self._costmap = msg
        self._costmap_time = time.monotonic()

    def _goal_cb(self, goal_handle):
        if self.goal_active:
            self.get_logger().warn(
                "rejecting /navigate_to_pose goal: a leg is already active")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.cancel_requested = True
        return CancelResponse.ACCEPT

    def _publish_mode(self):
        self.mode_pub.publish(UInt8(data=self.mode))

    def _publish_state(self, text):
        self.state_pub.publish(String(data=text))

    # ------------------------------------------------------------------- tf
    def _lookup_pose(self, target, source):
        try:
            transform = self.tf_buffer.lookup_transform(
                target, source, Time(), timeout=Duration(seconds=0.15))
        except Exception:
            return None
        # tf2 caches transforms for several seconds; reject stale results so a
        # short TF outage makes the dispatcher stop and wait instead of driving
        # on the last known pose.
        now = self.get_clock().now()
        stamp = Time.from_msg(transform.header.stamp)
        if (now - stamp).nanoseconds * 1e-9 > self.tf_max_age:
            return None
        translation = transform.transform.translation
        return (translation.x, translation.y,
                yaw_from_quaternion(transform.transform.rotation))

    def map_pose(self):
        return self._lookup_pose("map", "base_footprint")

    def odom_pose(self):
        return self._lookup_pose("odom", "base_footprint")

    def map_to_odom(self, x, y):
        """Convert a map point to the odom frame using the current TF."""
        map_pose = self.map_pose()
        odom_pose = self.odom_pose()
        if map_pose is None or odom_pose is None:
            return None
        # odom <- map: rotate/translate the map-frame delta into odom.
        dx = x - map_pose[0]
        dy = y - map_pose[1]
        c = math.cos(-map_pose[2] + odom_pose[2])
        s = math.sin(-map_pose[2] + odom_pose[2])
        return (odom_pose[0] + c * dx - s * dy,
                odom_pose[1] + s * dx + c * dy)

    # -------------------------------------------------------------- protocol
    def _drive(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)
        self.cmd = (float(vx), float(vy), float(wz))

    def _set_mode(self, mode):
        if mode == self.mode:
            return
        self._drive(0.0, 0.0, 0.0)
        time.sleep(0.1)
        self.get_logger().info(
            f"[MODE] {MODE_NAMES[self.mode]} -> {MODE_NAMES[mode]}")
        self.mode = mode
        self.mode_pub.publish(UInt8(data=mode))
        self.mode_log.append({
            "t": time.monotonic() - self._leg_start,
            "mode": mode,
            "phase": self.phase,
            "wheels": self._wheel_deg(),
            "speed": self._measured_motion(),
        })

    def _wheel_deg(self):
        return [math.degrees(self._joint_angles.get(name, 0.0))
                for name in WHEEL_ORDER]

    def _steer_error(self, angles):
        if time.monotonic() - self._joint_time > 2.0:
            return None
        error = 0.0
        for name in WHEEL_ORDER:
            current = self._joint_angles.get(name)
            if current is None:
                return None
            error = max(error, abs(normalize_angle(angles[name] - current)))
        return error

    def _ik_angles(self, vx, vy, wz):
        angles = {}
        for name, (xi, yi) in WHEELS.items():
            delta = math.atan2(vy + wz * xi, vx - wz * yi)
            if self.mode == MODE_CRAB and abs(delta) > math.pi / 2.0:
                delta -= math.copysign(math.pi, delta)
            angles[name] = delta
        return angles

    def _wait_steer(self, vx, vy, wz, label):
        angles = self._ik_angles(vx, vy, wz)
        deadline = time.monotonic() + self.steer_wait
        while time.monotonic() < deadline:
            self._drive(vx, vy, wz)
            error = self._steer_error(angles)
            if error is not None and error <= self.steer_tol:
                self.get_logger().info(
                    f"[{label}] steer ready: "
                    + ", ".join(f"{n}={math.degrees(angles[n]):+.1f}"
                                for n in WHEEL_ORDER))
                return True
            time.sleep(0.05)
        self.get_logger().warn(f"[{label}] steer feedback did not settle")
        return False

    def _measured_motion(self):
        pose = self.odom_pose()
        # Use the simulation clock: CSVs and stop detection are in sim seconds.
        now = self.get_clock().now().nanoseconds * 1e-9
        if pose is not None:
            self._history.append((now, pose[0], pose[1], pose[2]))
        while self._history and now - self._history[0][0] > 0.8:
            self._history.popleft()
        if len(self._history) < 2:
            return None
        base = None
        for sample in self._history:
            if now - sample[0] >= 0.15:
                base = sample
                break
        if base is None:
            base = self._history[0]
        end = self._history[-1]
        dt = end[0] - base[0]
        if dt < 1e-3:
            return None
        speed = math.hypot(end[1] - base[1], end[2] - base[2]) / dt
        wz = normalize_angle(end[3] - base[3]) / dt
        return (speed, wz)

    def _wait_stop(self, timeout=6.0, settle=None):
        settle = self.settle_time if settle is None else settle
        deadline = time.monotonic() + timeout
        stopped_since = None
        while time.monotonic() < deadline:
            self._drive(0.0, 0.0, 0.0)
            motion = self._measured_motion()
            if (motion is not None and motion[0] < self.stop_speed_eps
                    and abs(motion[1]) < self.stop_wz_eps):
                if stopped_since is None:
                    stopped_since = time.monotonic()
                elif time.monotonic() - stopped_since >= settle:
                    return True
            else:
                stopped_since = None
            time.sleep(0.05)
        return False

    def _wait_pose(self, timeout, hold=True):
        start = time.monotonic()
        deadline = start + timeout
        while time.monotonic() < deadline:
            pose = self.map_pose()
            if pose is not None:
                return pose
            if hold:
                self._drive(0.0, 0.0, 0.0)
            # AMCL only broadcasts map->odom after an update.  If the initial
            # scan was dropped, nudge it once so localisation becomes usable.
            if (time.monotonic() - start > 1.0
                    and time.monotonic() - self._last_nudge > 3.0
                    and self.nomotion_client.service_is_ready()):
                self._last_nudge = time.monotonic()
                self.get_logger().warn(
                    "map->base_footprint TF missing; requesting an AMCL "
                    "nomotion update")
                self.nomotion_client.call_async(Empty.Request())
            time.sleep(0.1)
        return None

    # ------------------------------------------------------------- recording
    def _record(self, label):
        if self._recorder is None:
            return
        now = time.monotonic()
        if now - self._rec_time < 0.1:
            return
        self._rec_time = now
        pose = self.map_pose()
        if pose is None:
            return
        dist, dyaw = self._errors(pose)
        motion = self._measured_motion() or (0.0, 0.0)
        self._recorder.row(now, label, self.mode, self.cmd, motion,
                           self._wheel_deg(), pose, dist, dyaw)

    def _errors(self, pose):
        dx = self.target[0] - pose[0]
        dy = self.target[1] - pose[1]
        return math.hypot(dx, dy), normalize_angle(self.target[2] - pose[2])

    def _feedback(self, goal_handle, pose, dist):
        now = time.monotonic()
        if now - self._last_feedback < 0.5:
            return
        self._last_feedback = now
        feedback = NavigateToPose.Feedback()
        feedback.current_pose.header.frame_id = "map"
        feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
        feedback.current_pose.pose.position.x = pose[0]
        feedback.current_pose.pose.position.y = pose[1]
        quaternion = quaternion_from_yaw(pose[2])
        feedback.current_pose.pose.orientation.x = quaternion[0]
        feedback.current_pose.pose.orientation.y = quaternion[1]
        feedback.current_pose.pose.orientation.z = quaternion[2]
        feedback.current_pose.pose.orientation.w = quaternion[3]
        feedback.distance_remaining = float(dist)
        feedback.navigation_time.sec = int(now - self._leg_start)
        goal_handle.publish_feedback(feedback)

    # -------------------------------------------------------- action helpers
    def _nav_send(self, target):
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                "internal /internal_navigate_to_pose action server is missing "
                "(check the bt_navigator remap)")
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = target[0]
        goal.pose.pose.position.y = target[1]
        quaternion = quaternion_from_yaw(target[2])
        goal.pose.pose.orientation.x = quaternion[0]
        goal.pose.pose.orientation.y = quaternion[1]
        goal.pose.pose.orientation.z = quaternion[2]
        goal.pose.pose.orientation.w = quaternion[3]
        future = self.nav_client.send_goal_async(goal)
        deadline = time.monotonic() + 10.0
        while not future.done() and time.monotonic() < deadline:
            self._drive(0.0, 0.0, 0.0)
            time.sleep(0.05)
        if not future.done():
            self.get_logger().error("internal NavigateToPose request timed out")
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("internal NavigateToPose goal was rejected")
            return False
        self._nav_handle = handle
        self._nav_result = handle.get_result_async()
        self.get_logger().info("[MODE] far leg handed to Nav2 (Ackermann)")
        return True

    def _nav_cancel(self):
        if self._nav_handle is None:
            return
        try:
            future = self._nav_handle.cancel_goal_async()
            deadline = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < deadline:
                self._drive(0.0, 0.0, 0.0)
                time.sleep(0.05)
        except Exception as exc:  # already finished / transport error
            self.get_logger().warn(f"cancel request failed: {exc}")

    def _nav_exit_status(self):
        if self._nav_result is None or not self._nav_result.done():
            return None
        try:
            return self._nav_result.result().status
        except Exception:
            return GoalStatus.STATUS_UNKNOWN

    def _wait_nav_exit(self, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._drive(0.0, 0.0, 0.0)
            if self._nav_exit_status() is not None:
                return True
            time.sleep(0.05)
        return False

    def _fresh_nav_cmd(self):
        if self._nav_cmd is None:
            return Twist()
        if time.monotonic() - self._nav_cmd_time > 0.5:
            return Twist()
        return self._nav_cmd

    # ----------------------------------------------------------- leg control
    def _execute_cb(self, goal_handle):
        self.goal_active = True
        self.cancel_requested = False
        self.leg_index += 1
        self.mode_log = []
        self._leg_start = time.monotonic()
        self._last_feedback = 0.0
        pose_msg = goal_handle.request.pose
        self.target = (pose_msg.pose.position.x,
                       pose_msg.pose.position.y,
                       yaw_from_quaternion(pose_msg.pose.orientation))
        self.get_logger().info(
            f"=== leg {self.leg_index}: goal ({self.target[0]:+.3f}, "
            f"{self.target[1]:+.3f}, yaw {math.degrees(self.target[2]):+.1f} deg) "
            f"frame={pose_msg.header.frame_id} ===")

        stamp = time.strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(
            self.log_dir, f"leg_{self.leg_index:02d}_{stamp}.csv")
        self._recorder = LegRecorder(csv_path)
        self._rec_time = 0.0

        ok = False
        reason = "unknown"
        try:
            ok, reason = self._run_leg(goal_handle)
        except Exception as exc:  # never leave the robot driving
            self.get_logger().error(f"leg exception: {exc}")
            ok, reason = False, f"exception: {exc}"
        finally:
            self._drive(0.0, 0.0, 0.0)
            self._wait_stop(3.0)
            self._recorder.close()
            self._write_summary(csv_path, ok, reason)
            self.goal_active = False
            self._publish_state(f"done ok={ok}")

        result = NavigateToPose.Result()
        if ok:
            self.get_logger().info(f"=== leg {self.leg_index}: SUCCEEDED ===")
            goal_handle.succeed()
        elif self.cancel_requested:
            self.get_logger().warn(f"=== leg {self.leg_index}: CANCELED ===")
            goal_handle.canceled()
        else:
            self.get_logger().error(
                f"=== leg {self.leg_index}: FAILED ({reason}) ===")
            goal_handle.abort()
        return result

    def _run_leg(self, goal_handle):
        pose = self._wait_pose(self.tf_start_timeout)
        if pose is None:
            return False, "map -> base_footprint TF unavailable"
        dist, dyaw = self._errors(pose)
        if dist > self.far_dist:
            branch = "FAR_ACKERMANN"
        elif dist <= self.pos_tol:
            branch = "NEAR_POSE_ONLY"
        elif abs(dyaw) <= self.yaw_tol:
            branch = "NEAR_CRAB_KEEP_YAW"
        else:
            branch = "NEAR_CRAB_ROTATE_FIRST"
        self.get_logger().info(
            f"[BRANCH] {branch}: d={dist:.3f} m, "
            f"dyaw={math.degrees(dyaw):+.2f} deg, "
            f"pose=({pose[0]:+.3f}, {pose[1]:+.3f}, "
            f"{math.degrees(pose[2]):+.1f})")
        self._publish_state(branch)
        if dist > self.far_dist:
            return self._run_far(goal_handle)
        # Near leg: before starting the direct spin/crab moves, check whether
        # the direct crab translation is blocked by the local costmap.  If the
        # goal is otherwise reachable from the side, hand this leg once to the
        # existing Nav2 planner/Ackermann tracking to detour around the
        # obstacle.  In-place rotations still go through _rotate_to() and its
        # footprint rotation sweep, so they only happen when space allows.
        if dist > self.pos_tol and self._direct_crab_blocked(pose, dyaw):
            self.get_logger().info(
                "[NEAR] direct crab path blocked by local costmap; "
                "delegating once to Nav2 detour")
            self._publish_state("NEAR_DETOUR_NAV2")
            return self._run_far(goal_handle)
        return self._run_terminal(goal_handle, "near")

    def _direct_crab_blocked(self, pose, dyaw):
        """True when the near-leg direct crab translation is unsafe.

        The near routine either crabs at the current yaw or rotates to the
        goal yaw first and then crabs.  The sweep is evaluated in the odom
        frame of the local costmap using the yaw the crab would actually use.
        """
        odom = self.odom_pose()
        target_odom = self.map_to_odom(self.target[0], self.target[1])
        if odom is None or target_odom is None:
            return False
        if abs(dyaw) <= self.yaw_tol:
            yaw_after = odom[2]
        else:
            yaw_after = normalize_angle(odom[2] + (self.target[2] - pose[2]))
        delta_odom = (target_odom[0] - odom[0], target_odom[1] - odom[1])
        return not self._crab_sweep_safe(
            (odom[0], odom[1], yaw_after), delta_odom)

    def _plan_to(self, start, goal):
        """Ask planner_server for a Hybrid-A* path (returns list of poses)."""
        if not self.plan_client.wait_for_server(timeout_sec=1.0):
            return None
        msg = ComputePathToPose.Goal()
        msg.start.header.frame_id = "map"
        msg.start.header.stamp = self.get_clock().now().to_msg()
        msg.start.pose.position.x = start[0]
        msg.start.pose.position.y = start[1]
        sq = quaternion_from_yaw(start[2])
        msg.start.pose.orientation.x = sq[0]
        msg.start.pose.orientation.y = sq[1]
        msg.start.pose.orientation.z = sq[2]
        msg.start.pose.orientation.w = sq[3]
        msg.goal.header.frame_id = "map"
        msg.goal.header.stamp = self.get_clock().now().to_msg()
        msg.goal.pose.position.x = goal[0]
        msg.goal.pose.position.y = goal[1]
        gq = quaternion_from_yaw(goal[2])
        msg.goal.pose.orientation.x = gq[0]
        msg.goal.pose.orientation.y = gq[1]
        msg.goal.pose.orientation.z = gq[2]
        msg.goal.pose.orientation.w = gq[3]
        msg.planner_id = "GridBased"
        msg.use_start = True
        future = self.plan_client.send_goal_async(msg)
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return None
        handle = future.result()
        if handle is None or not handle.accepted:
            return None
        result_future = handle.get_result_async()
        deadline = time.monotonic() + 4.0
        while not result_future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not result_future.done():
            try:
                self.plan_client.cancel_goal_async(handle)
            except Exception:
                pass
            return None
        path = result_future.result().result.path.poses
        if len(path) < 2:
            return None
        return [(p.pose.position.x, p.pose.position.y) for p in path]

    def _path_lookahead_yaw(self, points, lookahead):
        """Tangent heading of the planned path at ``lookahead`` metres."""
        if points is None or len(points) < 2:
            return None
        segments = []
        total = 0.0
        for a, b in zip(points, points[1:]):
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            segments.append((a, b, length))
            total += length
        if total < 0.2:
            return None

        def point_at(distance):
            acc = 0.0
            for a, b, length in segments:
                if length < 1e-6:
                    continue
                if acc + length >= distance:
                    ratio = (distance - acc) / length
                    return (a[0] + (b[0] - a[0]) * ratio,
                            a[1] + (b[1] - a[1]) * ratio)
                acc += length
            return points[-1]

        center = min(max(lookahead, 0.2), total - 0.05)
        p0 = point_at(max(0.0, center - 0.15))
        p1 = point_at(min(total, center + 0.15))
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        if math.hypot(dx, dy) < 1e-4:
            return None
        return math.atan2(dy, dx)

    def _run_far(self, goal_handle):
        pose = self.map_pose()
        if pose is None:
            return False, "TF lost before far leg"

        # Nav2 only needs to reach the goal position and an approach heading.
        # The final target yaw is corrected afterwards by the terminal 0x04.
        approach_yaw = math.atan2(self.target[1] - pose[1],
                                  self.target[0] - pose[0])
        nav_goal = (self.target[0], self.target[1], approach_yaw)
        self.phase = "far_plan"
        path = self._plan_to(pose, nav_goal)
        lookahead_yaw = self._path_lookahead_yaw(path, self.start_lookahead)
        if lookahead_yaw is None:
            self.get_logger().warn(
                "planner unavailable; aligning start-up to goal bearing")
            lookahead_yaw = approach_yaw

        # Start-up alignment: more than 60 deg off the feasible path's
        # lookahead direction -> spin to within 10 deg before handing to Nav2.
        start_error = normalize_angle(lookahead_yaw - pose[2])
        self.get_logger().info(
            f"[far] approach_yaw={math.degrees(approach_yaw):+.1f} deg, "
            f"path_lookahead={math.degrees(lookahead_yaw):+.1f} deg, "
            f"start_error={math.degrees(start_error):+.1f} deg, "
            f"path_len={0.0 if path is None else sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(path, path[1:])):.2f} m")
        if abs(start_error) > self.start_align:
            self.phase = "start_align"
            if not self._rotate_to(lookahead_yaw, self.start_handoff,
                                   "start_align"):
                return False, "start-up alignment failed"
            self._wait_stop(5.0)

        self.phase = "ackermann"
        if not self._nav_send(nav_goal):
            return False, "internal Nav2 goal rejected"
        self._set_mode(MODE_ACKERMANN)

        deadband_since = None
        takeover = None
        while True:
            if self.cancel_requested:
                self._nav_cancel()
                self._wait_nav_exit(6.0)
                self._wait_stop(5.0)
                return False, "canceled during Ackermann tracking"

            pose = self.map_pose()
            if pose is None:
                self._drive(0.0, 0.0, 0.0)
                self._wait_pose(self.tf_recovery_timeout)
                continue

            dist, dyaw = self._errors(pose)
            self._feedback(goal_handle, pose, dist)
            nav = self._fresh_nav_cmd()
            vx = clamp(nav.linear.x, 0.0, self.ack_vx_max)
            wz = nav.angular.z
            if vx > 1e-4:
                limit = vx / self.min_turning_radius
                wz = clamp(wz, -limit, limit)
            else:
                wz = 0.0

            if dist <= self.pos_tol:
                takeover = f"d={dist:.3f} m <= {self.pos_tol:.3f} m"
            elif (dist <= self.takeover_mid and abs(dyaw) > self.yaw_tol
                  and 0.0 < nav.linear.x < self.low_cmd_vx):
                takeover = (f"d={dist:.3f} m, |dyaw|="
                            f"{math.degrees(abs(dyaw)):.1f} deg, "
                            f"vx_cmd={nav.linear.x:.4f} m/s")
            else:
                motion = self._measured_motion()
                low_command = (abs(nav.linear.x) < self.deadband_vx
                               and abs(nav.angular.z) < self.deadband_wz)
                if (dist <= self.far_dist and low_command
                        and motion is not None
                        and motion[0] < self.stop_speed_eps):
                    if deadband_since is None:
                        deadband_since = time.monotonic()
                    elif (time.monotonic() - deadband_since
                          >= self.deadband_settle):
                        takeover = (f"low command in chassis deadband, "
                                    f"stopped {self.deadband_settle:.1f} s")
                else:
                    deadband_since = None

            status = self._nav_exit_status()
            if status is not None:
                if status == GoalStatus.STATUS_SUCCEEDED:
                    takeover = takeover or "Nav2 coarse goal succeeded"
                elif status in (GoalStatus.STATUS_ABORTED,
                                GoalStatus.STATUS_CANCELED):
                    takeover = takeover or f"Nav2 exited with status {status}"

            if takeover is not None:
                break

            self._drive(vx, 0.0, wz)
            self._record("ackermann")

        self.get_logger().info(f"[TAKEOVER] {takeover}")
        self._publish_state(f"takeover: {takeover}")
        self._drive(0.0, 0.0, 0.0)
        self._nav_cancel()
        self._wait_nav_exit(6.0)
        self._wait_stop(6.0)
        return self._run_terminal(goal_handle, "terminal")

    def _run_terminal(self, goal_handle, prefix):
        spins = 0
        crabs = 0
        deadline = time.monotonic() + self.terminal_timeout
        while time.monotonic() < deadline:
            if self.cancel_requested:
                self._wait_stop(5.0)
                return False, "canceled during terminal refinement"
            pose = self._wait_pose(self.tf_recovery_timeout)
            if pose is None:
                return False, "map -> base_footprint TF unavailable"
            dist, dyaw = self._errors(pose)
            self._feedback(goal_handle, pose, dist)
            self.get_logger().info(
                f"[{prefix}] d={dist:.3f} m, dyaw={math.degrees(dyaw):+.2f} deg "
                f"(spins {spins}/{self.max_spins}, crabs {crabs}/{self.max_crabs})")

            if dist <= self.pos_tol and abs(dyaw) <= self.yaw_tol:
                if self._wait_stop(6.0):
                    pose = self.map_pose()
                    if pose is None:
                        return False, "TF lost during final check"
                    dist, dyaw = self._errors(pose)
                    if (dist <= self.pos_tol
                            and abs(dyaw) <= self.yaw_tol):
                        self._wait_stop(0.5)
                        return True, "goal reached"
                continue

            if abs(dyaw) > self.yaw_tol and spins < self.max_spins:
                spins += 1
                self.phase = f"{prefix}_spin{spins}"
                if not self._rotate_to(self.target[2], self.yaw_tol,
                                       self.phase):
                    return False, "terminal rotation failed"
                self._wait_stop(5.0)
                continue

            if dist > self.pos_tol and crabs < self.max_crabs:
                crabs += 1
                self.phase = f"{prefix}_crab{crabs}"
                if not self._crab_to(self.target, self.phase):
                    return False, "terminal crab failed"
                self._wait_stop(5.0)
                continue

            return False, (f"terminal budget exhausted "
                           f"(d={dist:.3f} m, "
                           f"dyaw={math.degrees(dyaw):+.2f} deg)")

        return False, "terminal refinement timed out"

    # ------------------------------------------------------------ primitives
    def _rotate_to(self, target_yaw, tolerance, label):
        pose = self._wait_pose(5.0)
        if pose is None:
            return False
        error = normalize_angle(target_yaw - pose[2])
        if abs(error) <= tolerance:
            return True

        if not self._rotation_sweep_safe(pose[2], pose[2] + error):
            self.get_logger().error(
                f"[{label}] rotation sweep blocked by local costmap")
            return False

        self._set_mode(MODE_SPIN)
        odom_start = self.odom_pose()
        if odom_start is None:
            return False
        target_odom = odom_start[2] + error

        for pulse in range(2):
            odom = self.odom_pose()
            pulse_error = (normalize_angle(target_odom - odom[2])
                           if odom is not None else error)
            span = abs(pulse_error)
            deadline = time.monotonic() + 40.0 + span / self.spin_min * 3.0
            sign = 1.0 if pulse_error >= 0.0 else -1.0
            first = True
            while time.monotonic() < deadline:
                if self.cancel_requested:
                    break
                odom = self.odom_pose()
                if odom is None:
                    self._drive(0.0, 0.0, 0.0)
                    self._wait_pose(self.tf_recovery_timeout)
                    continue
                remaining = normalize_angle(target_odom - odom[2])
                if first:
                    self._wait_steer(0.0, 0.0,
                                     sign * max(self.spin_min, 0.08),
                                     f"{label} prepare")
                    first = False
                if abs(remaining) <= self.spin_deadband:
                    break
                if remaining * sign < 0.0:
                    sign = -sign
                magnitude = clamp(0.9 * abs(remaining),
                                  self.spin_min, self.spin_max)
                self._drive(0.0, 0.0, math.copysign(magnitude, remaining))
                self._record(label)
                time.sleep(0.05)

            self._drive(0.0, 0.0, 0.0)
            if not self._wait_stop(8.0):
                self.get_logger().warn(f"[{label}] stop not confirmed")
            pose = self._wait_pose(5.0)
            if pose is None:
                return False
            residual = normalize_angle(target_yaw - pose[2])
            self.get_logger().info(
                f"[{label}] pulse {pulse + 1}: yaw error "
                f"{math.degrees(residual):+.2f} deg")
            if abs(residual) <= tolerance:
                return True
            # AMCL may have shifted map->odom; retarget from the map residual.
            odom = self.odom_pose()
            if odom is None:
                return False
            target_odom = odom[2] + residual
            if not self._rotation_sweep_safe(pose[2], pose[2] + residual):
                self.get_logger().error(
                    f"[{label}] correction sweep blocked by local costmap")
                return False

        pose = self._wait_pose(5.0)
        if pose is None:
            return False
        final = normalize_angle(target_yaw - pose[2])
        return abs(final) <= tolerance

    def _crab_to(self, target, label):
        pose = self._wait_pose(5.0)
        if pose is None:
            return False
        delta = (target[0] - pose[0], target[1] - pose[1])
        odom = self.odom_pose()
        if odom is None:
            return False
        target_odom = self.map_to_odom(target[0], target[1])
        if target_odom is None:
            return False
        delta_odom = (target_odom[0] - odom[0], target_odom[1] - odom[1])
        if not self._crab_sweep_safe(odom, delta_odom):
            self.get_logger().error(
                f"[{label}] crab sweep blocked by local costmap")
            return False

        self._set_mode(MODE_CRAB)
        deadline = time.monotonic() + 60.0 + math.hypot(*delta) / self.crab_min * 3.0
        prepared = False
        stable = 0
        # Latch the sign of the body-x error.  A nearly lateral crab otherwise
        # flips between +90 and -90 deg as millimetre-level noise changes the
        # sign of ex, which makes the chassis re-gate the wheels every cycle.
        cos_yaw = math.cos(pose[2])
        sin_yaw = math.sin(pose[2])
        x_latch = 1.0 if (cos_yaw * delta[0] + sin_yaw * delta[1]) >= 0.0 else -1.0
        lateral_bias = 0.015
        while time.monotonic() < deadline:
            if self.cancel_requested:
                break
            pose = self.map_pose()
            if pose is None:
                self._drive(0.0, 0.0, 0.0)
                self._wait_pose(self.tf_recovery_timeout)
                continue
            dx = target[0] - pose[0]
            dy = target[1] - pose[1]
            dist = math.hypot(dx, dy)
            if dist <= self.crab_stop:
                stable += 1
                if stable >= 2:
                    break
            else:
                stable = 0
            cos_yaw = math.cos(pose[2])
            sin_yaw = math.sin(pose[2])
            ex = cos_yaw * dx + sin_yaw * dy
            ey = -sin_yaw * dx + cos_yaw * dy
            if abs(ex) < lateral_bias:
                ex = x_latch * lateral_bias
            direction = math.atan2(ey, ex)
            speed = clamp(self.crab_gain * dist, self.crab_min, self.crab_max)
            vx = speed * math.cos(direction)
            vy = speed * math.sin(direction)
            if not prepared:
                self._wait_steer(vx, vy, 0.0, f"{label} prepare")
                prepared = True
            self._drive(vx, vy, 0.0)
            self._record(label)
            time.sleep(0.05)

        self._drive(0.0, 0.0, 0.0)
        self._wait_stop(8.0)
        pose = self.map_pose()
        if pose is None:
            return False
        final = math.hypot(target[0] - pose[0], target[1] - pose[1])
        self.get_logger().info(
            f"[{label}] crab finished: position error {final:.3f} m, "
            f"yaw error {math.degrees(normalize_angle(target[2] - pose[2])):+.2f} deg")
        return final <= self.pos_tol

    # ---------------------------------------------------------- costmap sweep
    def _costmap_fresh(self):
        return (self._costmap is not None
                and time.monotonic() - self._costmap_time < 2.0)

    def _wait_costmap(self, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._costmap_fresh():
                return True
            time.sleep(0.05)
        return False

    def _cell_cost(self, x, y):
        grid = self._costmap
        if grid is None:
            return 0
        info = grid.info
        column = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        if column < 0 or row < 0 or column >= info.width or row >= info.height:
            return 0
        return grid.data[row * info.width + column]

    def _pose_sweep_safe(self, x, y, yaw):
        """True when no lethal (100) costmap cell lies inside the footprint.

        Checks every costmap cell whose centre falls inside the oriented
        footprint rectangle, instead of sampling a handful of boundary points.
        Only 100 (occupied) is treated as a collision; 99 is the inflation
        layer's inscribed-obstacle ring and is not an actual obstacle.
        """
        grid = self._costmap
        if grid is None:
            return True
        info = grid.info
        resolution = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        radius = math.hypot(FOOTPRINT_HALF_X, FOOTPRINT_HALF_Y)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        col_min = int(math.floor((x - radius - origin_x) / resolution))
        col_max = int(math.ceil((x + radius - origin_x) / resolution))
        row_min = int(math.floor((y - radius - origin_y) / resolution))
        row_max = int(math.ceil((y + radius - origin_y) / resolution))
        col_min = max(col_min, 0)
        row_min = max(row_min, 0)
        col_max = min(col_max, info.width - 1)
        row_max = min(row_max, info.height - 1)
        for row in range(row_min, row_max + 1):
            wy = origin_y + (row + 0.5) * resolution
            base = row * info.width
            for col in range(col_min, col_max + 1):
                if grid.data[base + col] < 100:
                    continue
                wx = origin_x + (col + 0.5) * resolution
                dx = wx - x
                dy = wy - y
                bx = cos_yaw * dx + sin_yaw * dy
                by = -sin_yaw * dx + cos_yaw * dy
                if abs(bx) <= FOOTPRINT_HALF_X and abs(by) <= FOOTPRINT_HALF_Y:
                    return False
        return True

    def _rotation_sweep_safe(self, yaw_from, yaw_to):
        pose = self.odom_pose()
        if pose is None:
            return False
        if not self._wait_costmap():
            self.get_logger().warn(
                "local costmap unavailable; rotation sweep check skipped")
            return True
        span = normalize_angle(yaw_to - yaw_from)
        steps = max(2, int(abs(span) / math.radians(5.0)) + 1)
        for index in range(steps + 1):
            # Sweep in the odom frame, matching the local costmap frame.
            yaw = pose[2] + span * index / steps
            if not self._pose_sweep_safe(pose[0], pose[1], yaw):
                return False
        return True

    def _crab_sweep_safe(self, pose, delta):
        """pose and delta are both in the odom frame of the local costmap."""
        if not self._wait_costmap():
            self.get_logger().warn(
                "local costmap unavailable; crab sweep check skipped")
            return True
        steps = max(2, int(math.hypot(*delta) / 0.02) + 1)
        for index in range(steps + 1):
            wx = pose[0] + delta[0] * index / steps
            wy = pose[1] + delta[1] * index / steps
            if not self._pose_sweep_safe(wx, wy, pose[2]):
                return False
        return True

    # ---------------------------------------------------------------- summary
    def _write_summary(self, csv_path, ok, reason):
        path = csv_path.replace(".csv", "_summary.txt")
        with open(path, "w") as handle:
            handle.write(f"leg {self.leg_index}\n")
            handle.write(f"target {self.target}\n")
            handle.write(f"ok {ok}\n")
            handle.write(f"reason {reason}\n")
            handle.write("mode transitions:\n")
            for entry in self.mode_log:
                wheels = ", ".join(f"{v:+.1f}" for v in entry["wheels"])
                motion = entry["speed"]
                speed = f"{motion[0]:.3f}" if motion else "n/a"
                handle.write(
                    f"  t={entry['t']:6.2f}s {MODE_NAMES[entry['mode']]} "
                    f"phase={entry['phase']} wheels_deg=[{wheels}] "
                    f"measured_speed={speed}\n")
        self.get_logger().info(f"leg trace: {csv_path} / {path}")


def main(args=None):
    rclpy.init(args=args)
    node = MultimodeDispatcher()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except rclpy.RCLError:
            pass


if __name__ == "__main__":
    main()
