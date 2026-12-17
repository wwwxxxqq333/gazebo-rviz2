#!/usr/bin/env python3
"""Four-Wheel Independent Drive & Steering (FWIDS) kinematic controller.

Kinematics model (general 4WS / omni):
  delta_i = atan2(vy + wz*xi, vx - wz*yi)
  vwheel_i = sqrt((vx - wz*yi)^2 + (vy + wz*xi)^2)

Explicit motion modes (simulation codes, published on /motion_mode by the
multimode dispatcher):

  0x01 ACKERMANN  front/rear opposite steer.  Contract: vx >= 0, vy = 0 and
                  |wz| <= vx / min_turning_radius.  Enforced here as a safety
                  net even if the dispatcher misbehaves.
  0x02 CRAB       four wheels parallel.  Contract: wz = 0.  Driving direction
                  is folded into +-90 deg, reversing the wheel speed instead.
  0x04 SPIN       in-place rotation.  Contract: vx = vy = 0, only wz.
  0x00 LEGACY     no mode enforcement (keeps the older launch files working).

Mode switching safety: whenever the mode changes, the rotor speed is forced to
zero until all four steering joints have reached the wheel angles requested by
the new mode (measured from /joint_states).  Only then is wheel speed applied.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, UInt8

MODE_LEGACY = 0x00
MODE_ACKERMANN = 0x01
MODE_CRAB = 0x02
MODE_SPIN = 0x04

MODE_NAMES = {
    MODE_LEGACY: "0x00 LEGACY",
    MODE_ACKERMANN: "0x01 ACKERMANN",
    MODE_CRAB: "0x02 CRAB",
    MODE_SPIN: "0x04 SPIN",
}


class FWIDSKinematicController(Node):
    def __init__(self):
        super().__init__("fwids_kinematic_controller")

        self.tire_radius = 0.1015

        # Wheel positions (xi, yi) from the vehicle centre.
        self.wheels = {
            "front_left": (0.24, 0.19),
            "front_right": (0.24, -0.19),
            "rear_left": (-0.24, 0.19),
            "rear_right": (-0.24, -0.19),
        }
        self.wheel_order = ["front_left", "front_right",
                            "rear_left", "rear_right"]
        self.steer_joint = {
            name: f"{name}_wheel_steer_joint" for name in self.wheels}
        self.rotor_joint = {
            name: f"{name}_wheel_rotor_joint" for name in self.wheels}
        self._joint_to_wheel = {
            joint: name for name, joint in self.steer_joint.items()}

        # ---- parameters --------------------------------------------------
        self.declare_parameter("min_turning_radius", 0.50)
        self.declare_parameter("steer_tolerance", 0.06)
        self.declare_parameter("steer_feedback_timeout", 2.0)
        self.declare_parameter("cmd_watchdog", 0.5)
        self.declare_parameter("max_rotor_accel", 50.0)
        self.declare_parameter("large_steer_jump", 0.35)
        self.declare_parameter("default_mode", MODE_LEGACY)
        self.min_turning_radius = float(
            self.get_parameter("min_turning_radius").value)
        self.steer_tolerance = float(
            self.get_parameter("steer_tolerance").value)
        self.steer_feedback_timeout = float(
            self.get_parameter("steer_feedback_timeout").value)
        self.cmd_watchdog = float(self.get_parameter("cmd_watchdog").value)
        self.max_rotor_accel = float(
            self.get_parameter("max_rotor_accel").value)
        self.large_steer_jump = float(
            self.get_parameter("large_steer_jump").value)
        self.mode = int(self.get_parameter("default_mode").value)

        # ---- state -------------------------------------------------------
        self.steer_pos = {}
        self.rotor_vel = {}
        self._joint_stamp = None
        self._rotor_cmd = {name: 0.0 for name in self.wheels}
        self._last_cmd = None
        self._last_cmd_time = None
        self._target_angles = {name: 0.0 for name in self.wheels}
        self._steer_ready = False
        self._mode_gate = False
        self._ready_published = None
        self._last_summary = 0.0

        # ---- ROS interfaces ---------------------------------------------
        self.steer_pubs = {}
        self.rotor_pubs = {}
        for name in self.wheels:
            self.steer_pubs[name] = self.create_publisher(
                Float64MultiArray, f"/{name}_steer_controller/commands", 10)
            self.rotor_pubs[name] = self.create_publisher(
                Float64MultiArray, f"/{name}_rotor_controller/commands", 10)

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.mode_pub = self.create_publisher(UInt8, "/motion_mode_state", latched)
        self.ready_pub = self.create_publisher(Bool, "/steer_ready", 10)
        self.angle_pub = self.create_publisher(
            Float64MultiArray, "/wheel_angles", 10)

        self.create_subscription(UInt8, "/motion_mode", self.mode_callback, latched)
        self.create_subscription(JointState, "/joint_states",
                                 self.joint_state_callback, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_callback, 10)

        self.create_timer(0.1, self.watchdog_callback)

        self.get_logger().info(
            "FWIDS kinematic controller ready (mode gate on /motion_mode, "
            f"min turning radius {self.min_turning_radius:.2f} m)")
        self.mode_pub.publish(UInt8(data=self.mode))

    # ------------------------------------------------------------------ ROS
    def joint_state_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            wheel = self._joint_to_wheel.get(name)
            if wheel is not None:
                self.steer_pos[wheel] = float(position)
        for name, velocity in zip(msg.name, msg.velocity):
            for wheel, joint in self.rotor_joint.items():
                if name == joint:
                    self.rotor_vel[wheel] = float(velocity)
        self._joint_stamp = self.get_clock().now()

    def mode_callback(self, msg: UInt8):
        mode = int(msg.data)
        if mode not in (MODE_LEGACY, MODE_ACKERMANN, MODE_CRAB, MODE_SPIN):
            self.get_logger().warn(f"unknown motion mode 0x{mode:02X} ignored")
            return
        if mode == self.mode:
            return
        self.get_logger().info(
            f"mode switch {MODE_NAMES[self.mode]} -> {MODE_NAMES[mode]}; "
            "wheel speed held at zero until steer feedback matches")
        self.mode = mode
        self._rotor_cmd = {name: 0.0 for name in self.wheels}
        self._last_cmd = None
        self._steer_ready = False
        self._mode_gate = mode != MODE_LEGACY
        self._publish_rotor_zero()
        self.mode_pub.publish(UInt8(data=self.mode))

    def watchdog_callback(self):
        if self._last_cmd_time is None:
            return
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        if age > self.cmd_watchdog:
            self._publish_rotor_zero()
            self._last_cmd = None
            self._last_cmd_time = None
            self._set_ready(False)

    # -------------------------------------------------------------- shaping
    def _shape(self, vx, vy, wz):
        """Apply the contract of the active mode."""
        if self.mode == MODE_ACKERMANN:
            vx = max(0.0, vx)
            vy = 0.0
            if vx > 1e-4:
                max_wz = vx / self.min_turning_radius
                if abs(wz) > max_wz:
                    self.get_logger().warn(
                        f"ackermann curvature clamp: |wz| {abs(wz):.3f} -> "
                        f"{max_wz:.3f} (R_min {self.min_turning_radius:.2f} m)",
                        throttle_duration_sec=2.0)
                    wz = math.copysign(max_wz, wz)
            else:
                wz = 0.0
        elif self.mode == MODE_CRAB:
            wz = 0.0
        elif self.mode == MODE_SPIN:
            vx = 0.0
            vy = 0.0
        return vx, vy, wz

    def _inverse_kinematics(self, vx, vy, wz):
        angles = {}
        speeds = {}
        for name, (xi, yi) in self.wheels.items():
            num = vy + wz * xi
            den = vx - wz * yi
            delta = math.atan2(num, den)
            v_wheel = math.hypot(den, num)
            if self.mode == MODE_CRAB and abs(delta) > math.pi / 2.0:
                # Fold the drive direction into +-90 deg and reverse the wheel.
                delta -= math.copysign(math.pi, delta)
                v_wheel = -v_wheel
            angles[name] = delta
            speeds[name] = v_wheel / self.tire_radius
        return angles, speeds

    # ---------------------------------------------------------- cmd handling
    def cmd_vel_callback(self, msg: Twist):
        vx, vy, wz = self._shape(msg.linear.x, msg.linear.y, msg.angular.z)
        self._apply(vx, vy, wz)

    def _apply(self, vx, vy, wz):
        self._last_cmd = (vx, vy, wz)
        self._last_cmd_time = self.get_clock().now()

        still = (abs(vx) < 1e-6 and abs(vy) < 1e-6 and abs(wz) < 1e-6)
        if still:
            self._publish_rotor_zero()
            self._set_ready(True)
            return

        angles, speeds = self._inverse_kinematics(vx, vy, wz)
        self._target_angles = angles
        for name in self.wheels:
            self.steer_pubs[name].publish(Float64MultiArray(data=[angles[name]]))

        gated = False
        if self.mode != MODE_LEGACY:
            error = self._max_steer_error(angles)
            if error is None:
                gated = True
            elif self._mode_gate:
                if error <= self.steer_tolerance:
                    self._mode_gate = False
                    self.get_logger().info(
                        f"[{MODE_NAMES[self.mode]}] mode gate released "
                        f"(steer error {math.degrees(error):.1f} deg)")
                else:
                    gated = True
            elif error > self.large_steer_jump:
                # A sudden large steering change while driving would scrub the
                # tyres; treat it like a new mode switch.
                self._mode_gate = True
                gated = True
            if gated:
                self._publish_rotor_zero()

        if gated:
            self._set_ready(False)
            self._log_gate(angles)
            return

        max_step = self.max_rotor_accel * 0.05
        for name in self.wheels:
            target = speeds[name]
            prev = self._rotor_cmd[name]
            self._rotor_cmd[name] = max(prev - max_step,
                                        min(prev + max_step, target))
            self.rotor_pubs[name].publish(
                Float64MultiArray(data=[self._rotor_cmd[name]]))
        self._set_ready(True)
        self._log_summary(vx, vy, wz)

    def _max_steer_error(self, angles):
        if self._joint_stamp is None:
            return None
        age = (self.get_clock().now() - self._joint_stamp).nanoseconds * 1e-9
        if age > self.steer_feedback_timeout:
            return None
        error = 0.0
        for name in self.wheels:
            current = self.steer_pos.get(name)
            if current is None:
                return None
            error = max(error, abs(self._wrap(angles[name] - current)))
        return error

    @staticmethod
    def _wrap(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _publish_rotor_zero(self):
        for name in self.wheels:
            self._rotor_cmd[name] = 0.0
            self.rotor_pubs[name].publish(Float64MultiArray(data=[0.0]))

    def _set_ready(self, ready):
        if ready == self._ready_published:
            return
        self._ready_published = ready
        self.ready_pub.publish(Bool(data=ready))

    def _publish_angles(self):
        self.angle_pub.publish(Float64MultiArray(
            data=[self.steer_pos.get(n, 0.0) for n in self.wheel_order]))

    def _log_gate(self, angles):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_summary < 1.0:
            return
        self._last_summary = now
        self._publish_angles()
        target = ", ".join(
            f"{n}={math.degrees(angles[n]):+.1f}" for n in self.wheel_order)
        self.get_logger().info(
            f"[{MODE_NAMES[self.mode]}] steer gate: holding wheel speed at zero "
            f"(target {target})")

    def _log_summary(self, vx, vy, wz):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_summary < 3.0:
            return
        self._last_summary = now
        self._publish_angles()
        measured = ", ".join(
            f"{n}={math.degrees(self.steer_pos.get(n, 0.0)):+.1f}"
            for n in self.wheel_order)
        self.get_logger().info(
            f"[{MODE_NAMES[self.mode]}] cmd vx={vx:+.3f} vy={vy:+.3f} "
            f"wz={wz:+.3f} | wheels {measured}")


def main(args=None):
    rclpy.init(args=args)
    node = FWIDSKinematicController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
