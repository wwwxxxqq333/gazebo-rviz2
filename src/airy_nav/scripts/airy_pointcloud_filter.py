#!/usr/bin/env python3
"""Condition the simulated 96-beam Airy cloud for Nav2.

Input
-----
/rslidar_points : sensor_msgs/PointCloud2, frame ``airy_ray_link``
    Raw Gazebo output of the inverted Airy (kept for debugging).  The ray
origin is 0.042859 m along airy_link +Z from the mounting face
(z = 0.8675 m), so it sits at z = 0.824641 m above the ground with its
+Z axis pointing down.

Outputs
-------
/rslidar_points_nav : sensor_msgs/PointCloud2, frame ``base_footprint``
    Self returns removed and ground dropped (z >= min_nav_height).
    This is the cloud fed to the Nav2 VoxelLayer for obstacle marking.
/rslidar_points_clear : sensor_msgs/PointCloud2, frame ``base_footprint``
    Self returns removed but ground points kept, used by the clearing-only
    VoxelLayer source ``nav_clear`` (with ``sensor_frame: airy_ray_link`` so
    Nav2 ray-traces from the actual Airy ray origin).
/scan : sensor_msgs/LaserScan, frame ``laser_link``
    360 deg planar projection of the self-filtered cloud slice
    z in [0.20, 1.20] m, fed to AMCL.  ``laser_link`` stays horizontal at
    the radar XY (0.325, 0) and ray-origin height.  Directions shadowed by
    the vehicle body or bracket columns produce no valid returns.

Self-rejection uses small per-part envelopes (WL100 shell, four wheel
modules, base plate, left/right columns separately, top crossbeam, Airy
mounting plate and Airy housing) in ``base_footprint``.  The two bracket
columns are filtered independently, so the 205 mm clear opening between
them and the rear view corridor keep real shelf returns.

The mounting inversion lives only in the fixed TF chain
(body -> airy_bracket_link -> airy_mount_link -> airy_link ->
airy_ray_link); the Gazebo sensor has a zero pose and its raw cloud frame
is ``airy_ray_link``.  TF lookups use the cloud's original header stamp
before the points are transformed to ``base_footprint``; no coordinate
flip is duplicated here.
"""

import math

import numpy as np

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time

from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


class AiryPointCloudFilter(Node):
    def __init__(self):
        super().__init__("airy_pointcloud_filter")

        self.declare_parameter("input_topic", "/rslidar_points")
        self.declare_parameter("filtered_topic", "/rslidar_points_nav")
        self.declare_parameter("clear_topic", "/rslidar_points_clear")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("scan_frame", "laser_link")
        self.declare_parameter("scan_z_min", 0.20)
        self.declare_parameter("scan_z_max", 1.20)
        self.declare_parameter("scan_range_min", 0.15)
        self.declare_parameter("scan_range_max", 20.0)
        self.declare_parameter("scan_bins", 360)
        # Ground returns are useless for obstacle avoidance and the VoxelLayer
        # marks every point that falls inside its voxel z range, so drop the
        # floor here instead of relying on min_obstacle_height.
        self.declare_parameter("min_nav_height", 0.12)
        # Keep the sensor's own timestamp: the cloud content is a snapshot taken
        # at that instant, and AMCL/costmaps look up TF from their own history.
        # Re-stamping with a fixed delay would pair an old measurement with a
        # newer pose and bias scan matching during spin/crab segments.
        self.declare_parameter("restamp_to_now", False)
        self.declare_parameter("stamp_delay", 0.20)

        input_topic = self.get_parameter("input_topic").value
        filtered_topic = self.get_parameter("filtered_topic").value
        clear_topic = self.get_parameter("clear_topic").value
        scan_topic = self.get_parameter("scan_topic").value
        self.base_frame = self.get_parameter("base_frame").value
        self.scan_frame = self.get_parameter("scan_frame").value
        self.scan_z_min = float(self.get_parameter("scan_z_min").value)
        self.scan_z_max = float(self.get_parameter("scan_z_max").value)
        self.scan_range_min = float(self.get_parameter("scan_range_min").value)
        self.scan_range_max = float(self.get_parameter("scan_range_max").value)
        self.scan_bins = int(self.get_parameter("scan_bins").value)
        self.min_nav_height = float(self.get_parameter("min_nav_height").value)
        self.restamp_to_now = bool(self.get_parameter("restamp_to_now").value)
        self.stamp_delay = float(self.get_parameter("stamp_delay").value)

        self.scan_angle_increment = 2.0 * math.pi / self.scan_bins
        self._warn_time_ns = 0

        # Small per-part self envelopes in base_footprint (metres, ~3-5 mm
        # margin around the actual collision geometry).  The two bracket
        # columns are separate entries: the 205 mm opening between them
        # (y -0.1025..+0.1025) is never covered, so real points seen through
        # the opening or behind the vehicle are preserved.
        # (name, xmin, xmax, ymin, ymax, zmin, zmax)
        self.exclusion_boxes = [
            # WL100 body shell collision box
            ("wl100_shell", -0.375, 0.370, -0.260, 0.260, 0.127, 0.373),
            # bracket base plate: 120 x 270 x 8 mm on the T-slot top
            ("bracket_base_plate", 0.154, 0.280, -0.138, 0.138, 0.3645, 0.3785),
            # left column: x 0.202..0.232, y 0.1025..0.1325, z 0.3755..0.8425
            ("bracket_column_left", 0.199, 0.235, 0.0995, 0.1355, 0.3725, 0.8455),
            # right column: same x/z, y -0.1325..-0.1025
            ("bracket_column_right", 0.199, 0.235, -0.1355, -0.0995, 0.3725, 0.8455),
            # top crossbeam: 40 x 270 x 25 mm at z 0.8425..0.8675
            ("top_crossbeam", 0.194, 0.240, -0.138, 0.138, 0.8395, 0.8705),
            # Airy mounting plate 176 x 78 x 5 mm at z 0.8675..0.8725
            ("airy_mount_plate", 0.180, 0.362, -0.042, 0.042, 0.8645, 0.8755),
            # inverted Airy housing + inward connector (z 0.829..0.8675)
            ("airy_housing", 0.284, 0.359, -0.034, 0.034, 0.8265, 0.8705),
        ]
        # Wheel collision spheres r = 0.1015 at (+/-0.24, +/-0.19, 0.1015).
        for prefix, sx, sy in (("wheel_front_left", 0.24, 0.19),
                               ("wheel_front_right", 0.24, -0.19),
                               ("wheel_rear_left", -0.24, 0.19),
                               ("wheel_rear_right", -0.24, -0.19)):
            self.exclusion_boxes.append((
                prefix, sx - 0.110, sx + 0.110, sy - 0.110, sy + 0.110,
                -0.005, 0.215))

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=True)

        # Reliable outputs: RViz2 and AMCL request RELIABLE subscribers while
        # Nav2 / SLAM Toolbox use BEST_EFFORT; a RELIABLE publisher matches
        # both and avoids "... incompatible QoS ... RELIABILITY" warnings.
        output_qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cloud_pub = self.create_publisher(
            PointCloud2, filtered_topic, output_qos)
        self.clear_pub = self.create_publisher(
            PointCloud2, clear_topic, output_qos)
        self.scan_pub = self.create_publisher(
            LaserScan, scan_topic, output_qos)
        self.cloud_sub = self.create_subscription(
            PointCloud2, input_topic, self.cloud_callback,
            qos_profile_sensor_data)

        self.get_logger().info(
            f"Airy filter ready: {input_topic} -> {filtered_topic} + "
            f"{clear_topic} + {scan_topic}")

    # ------------------------------------------------------------------ TF
    def _lookup(self, target, source, query_time=None):
        if query_time is None:
            query_time = Time()
        try:
            return self.tf_buffer.lookup_transform(
                target, source, query_time, timeout=Duration(seconds=0.1))
        except Exception as exc:  # tf2 raises several exception types
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._warn_time_ns > 5_000_000_000:
                self._warn_time_ns = now_ns
                self.get_logger().warn(
                    f"TF {target} <- {source} @ {query_time.nanoseconds} "
                    f"unavailable: {exc}")
            return None

    @staticmethod
    def _rotation_translation(tf_msg):
        q = tf_msg.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        xx, yy, zz = x * x, y * y, z * z
        xy, xz, yz = x * y, x * z, y * z
        wx, wy, wz = w * x, w * y, w * z
        rot = np.array([
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ], dtype=np.float64)
        trans = np.array([
            tf_msg.transform.translation.x,
            tf_msg.transform.translation.y,
            tf_msg.transform.translation.z,
        ], dtype=np.float64)
        return rot, trans

    # --------------------------------------------------------------- cloud
    @staticmethod
    def _read_float_field(data, fields, name):
        field = fields.get(name)
        if field is None or field.datatype != PointField.FLOAT32:
            return None
        off = field.offset
        return data[:, off:off + 4].copy().view("<f4").ravel().astype(np.float64)

    def cloud_callback(self, msg: PointCloud2):
        n = msg.width * msg.height
        if n == 0 or msg.point_step == 0:
            return

        fields = {f.name: f for f in msg.fields}
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        need = n * msg.point_step
        if raw.size < need:
            return
        table = raw[:need].reshape(n, msg.point_step)

        x = self._read_float_field(table, fields, "x")
        y = self._read_float_field(table, fields, "y")
        z = self._read_float_field(table, fields, "z")
        if x is None or y is None or z is None:
            return
        intensity = self._read_float_field(table, fields, "intensity")
        if intensity is None:
            intensity = np.zeros(n, dtype=np.float64)

        valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if not np.any(valid):
            return
        points = np.column_stack((x[valid], y[valid], z[valid]))
        intensity = intensity[valid]

        # Look up TF at the cloud's original timestamp so each point is
        # registered to the base pose at the instant the snapshot was taken.
        cloud_stamp = Time.from_msg(msg.header.stamp)
        tf_bf = self._lookup(self.base_frame, msg.header.frame_id, cloud_stamp)
        tf_scan = self._lookup(self.scan_frame, self.base_frame, cloud_stamp)
        if tf_bf is None or tf_scan is None:
            return

        rot_bf, trans_bf = self._rotation_translation(tf_bf)
        points_bf = points @ rot_bf.T + trans_bf

        # Geometric rejection of the vehicle itself using per-part envelopes.
        keep = np.ones(points_bf.shape[0], dtype=bool)
        px, py, pz = points_bf[:, 0], points_bf[:, 1], points_bf[:, 2]
        for _name, x0, x1, y0, y1, z0, z1 in self.exclusion_boxes:
            inside = ((px >= x0) & (px <= x1) &
                      (py >= y0) & (py <= y1) &
                      (pz >= z0) & (pz <= z1))
            keep &= ~inside

        points_self_filtered = points_bf[keep]
        intensity_self_filtered = intensity[keep]

        # Navigation cloud: also drop floor returns for obstacle marking.
        nav_keep = points_self_filtered[:, 2] >= self.min_nav_height
        points_nav = points_self_filtered[nav_keep]
        intensity_nav = intensity_self_filtered[nav_keep]

        # Clearing cloud: self-filtered but ground retained for ray clearing.
        points_clear = points_self_filtered
        intensity_clear = intensity_self_filtered

        if self.restamp_to_now:
            now = self.get_clock().now()
            delay_ns = int(self.stamp_delay * 1e9)
            if now.nanoseconds > delay_ns:
                stamp_time = now - Duration(seconds=self.stamp_delay)
            else:
                stamp_time = now  # simulation has not advanced that far yet
            stamp = stamp_time.to_msg()
        else:
            stamp = msg.header.stamp

        self._publish_cloud(self.cloud_pub, stamp, points_nav, intensity_nav)
        self._publish_cloud(self.clear_pub, stamp, points_clear, intensity_clear)
        self._publish_scan(stamp, points_self_filtered, tf_scan)

    def _publish_cloud(self, publisher, stamp, points, intensity):
        n = points.shape[0]
        payload = np.empty((n, 4), dtype="<f4")
        payload[:, 0:3] = points
        payload[:, 3] = intensity

        out = PointCloud2()
        out.header.stamp = stamp
        out.header.frame_id = self.base_frame
        out.height = 1
        out.width = n
        out.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12,
                       datatype=PointField.FLOAT32, count=1),
        ]
        out.is_bigendian = False
        out.point_step = 16
        out.row_step = 16 * n
        out.is_dense = True
        out.data = payload.tobytes()
        publisher.publish(out)

    def _publish_scan(self, stamp, points_bf, tf_scan):
        z = points_bf[:, 2]
        selected = points_bf[(z >= self.scan_z_min) & (z <= self.scan_z_max)]

        ranges = np.full(self.scan_bins, np.inf, dtype=np.float32)
        if selected.shape[0] > 0:
            rot, trans = self._rotation_translation(tf_scan)
            points_scan = selected @ rot.T + trans
            r = np.hypot(points_scan[:, 0], points_scan[:, 1])
            angle = np.arctan2(points_scan[:, 1], points_scan[:, 0])

            in_range = (r >= self.scan_range_min) & (r <= self.scan_range_max)
            if np.any(in_range):
                idx = np.floor(
                    (angle[in_range] + math.pi) / self.scan_angle_increment
                ).astype(np.int64)
                np.clip(idx, 0, self.scan_bins - 1, out=idx)
                np.minimum.at(ranges, idx, r[in_range].astype(np.float32))

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.scan_frame
        scan.angle_min = -math.pi
        scan.angle_increment = self.scan_angle_increment
        scan.angle_max = -math.pi + self.scan_angle_increment * (self.scan_bins - 1)
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = self.scan_range_min
        scan.range_max = self.scan_range_max
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = AiryPointCloudFilter()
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
