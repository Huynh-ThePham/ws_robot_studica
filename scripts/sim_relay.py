#!/usr/bin/env python3
"""Relay a few Ignition Gazebo topics into clean ROS 2 topics + TF.

This node turns the raw simulator output into a realistic robot estimate plus a
separate ground-truth reference:

  1. WHEEL ODOMETRY (/wheel_odom).  The DiffDrive plugin integrates the
     velocity-controlled wheel joints into ``wheel_odom`` -- just like a real
     robot reading its encoders.  Because the skid-steer wheels slip during
     turns, that estimate already drifts from the true pose.  On top of that
     drift we add an encoder-style motion noise (translation / rotation noise
     proportional to how far the wheels turned) and a small velocity noise, then
     re-integrate the result into ``/wheel_odom``.  The main ``/odom`` estimate
     comes from OpenVINS (stereo + IMU) via ``scripts/vio_odom_relay.py``; wheel
     odometry is kept for comparison only.

  2. GROUND TRUTH (/ground_truth/odom).  The OdometryPublisher reports the exact
     world pose with no slip and no noise.  We republish it in the global
     ``map`` frame so it can be compared against ``/odom`` or a SLAM pose (e.g.
     with evo).  It is published as a TOPIC ONLY -- broadcasting it as TF would
     give ``base_footprint`` two parents and corrupt the tree.

  3. MAP FRAME.  A static identity ``map -> odom`` is published so the drifting
     estimate and the ground truth can be overlaid live in RViz (both resolve in
     ``map``; they coincide at t=0 and visibly separate as odometry drifts).
     Disable it with ``publish_map_tf:=false`` when a real SLAM node already
     provides ``map -> odom``.

  4. DEPTH CLOUD frame.  The depth point cloud is stamped with the scoped sensor
     frame; we restamp it in ``depth_camera_link`` (same X-forward/Y-left/Z-up
     body convention Ignition emits), so RViz does not double-rotate it.

  5. DEPTH CAMERA INFO.  Ignition's ``depth_camera`` publishes a CameraInfo whose
     intrinsics are for the wrong resolution (a 320x240 / 60-deg default) and do
     not match the real 640x480 depth image.  We rebuild a correct pinhole ``K``
     from the actual image size and the configured horizontal FOV (``depth_hfov``)
     and republish it on ``/depth_camera/camera_info``.

The original Gazebo header stamp (simulation time) is preserved on every
message, which keeps the whole TF tree on a single, monotonic clock.
"""

import math
import random

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

MAP_FRAME = 'map'
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_footprint'
DEPTH_CLOUD_FRAME = 'depth_camera_link'


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angnorm(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class SimRelay(Node):
    def __init__(self) -> None:
        super().__init__('sim_relay')

        # Encoder / wheel-odometry noise model (added on top of the physical
        # skid-steer slip the DiffDrive estimate already contains). Tunable so
        # the platform can model anything from a clean to a sloppy drivetrain.
        self.declare_parameter('noise_trans', 0.02)       # stddev per metre driven
        self.declare_parameter('noise_rot', 0.02)         # stddev (rad) per rad turned
        self.declare_parameter('noise_drift', 0.01)       # heading drift (rad) per metre
        self.declare_parameter('vel_noise_lin', 0.01)     # m/s stddev on reported vx
        self.declare_parameter('vel_noise_ang', 0.02)     # rad/s stddev on reported wz
        self.declare_parameter('noise_seed', -1)          # >=0 for reproducible runs
        self.declare_parameter('publish_map_tf', True)    # static map->odom identity
        self.declare_parameter('depth_hfov', 1.3788)      # depth HFOV (rad); matches the xacro
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('publish_wheel_odom_tf', False)

        self._k_trans = float(self.get_parameter('noise_trans').value)
        self._k_rot = float(self.get_parameter('noise_rot').value)
        self._k_drift = float(self.get_parameter('noise_drift').value)
        self._k_vlin = float(self.get_parameter('vel_noise_lin').value)
        self._k_vang = float(self.get_parameter('vel_noise_ang').value)
        self._depth_hfov = float(self.get_parameter('depth_hfov').value)
        self._wheel_topic = str(self.get_parameter('wheel_odom_topic').value)
        self._pub_wheel_tf = bool(self.get_parameter('publish_wheel_odom_tf').value)
        seed = int(self.get_parameter('noise_seed').value)
        self._rng = random.Random(seed if seed >= 0 else None)

        # Integrated noisy-odometry state (the /odom estimate).
        self._init = False
        self._x = self._y = self._yaw = 0.0
        self._px = self._py = self._pyaw = 0.0  # previous wheel-odom pose

        self._tf = TransformBroadcaster(self)
        self._wheel_pub = self.create_publisher(Odometry, self._wheel_topic, 10)
        self._gt_pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self._pc_pub = self.create_publisher(PointCloud2, '/depth_camera/points', 10)
        self._depth_info_pub = self.create_publisher(
            CameraInfo, '/depth_camera/camera_info', 10)

        self.create_subscription(Odometry, '/odom_gz', self._on_wheel_odom, 10)
        self.create_subscription(Odometry, '/ground_truth_gz', self._on_ground_truth, 10)
        self.create_subscription(
            PointCloud2, '/depth_camera/points_gz', self._on_pointcloud,
            qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/depth_camera/camera_info_gz', self._on_depth_info, 10)

        if bool(self.get_parameter('publish_map_tf').value):
            self._static_tf = StaticTransformBroadcaster(self)
            static = TransformStamped()
            static.header.stamp = self.get_clock().now().to_msg()
            static.header.frame_id = MAP_FRAME
            static.child_frame_id = ODOM_FRAME
            static.transform.rotation.w = 1.0
            self._static_tf.sendTransform(static)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)

        if not self._init:
            self._x, self._y, self._yaw = p.x, p.y, yaw
            self._px, self._py, self._pyaw = p.x, p.y, yaw
            self._init = True
        else:
            # Incremental motion reported by the wheel encoders, expressed in the
            # robot body frame at the previous step (forward + lateral + yaw).
            dx_w, dy_w = p.x - self._px, p.y - self._py
            c, s = math.cos(self._pyaw), math.sin(self._pyaw)
            d_fwd = dx_w * c + dy_w * s
            d_lat = -dx_w * s + dy_w * c
            d_yaw = angnorm(yaw - self._pyaw)
            self._px, self._py, self._pyaw = p.x, p.y, yaw

            # Add encoder noise scaled by how much the wheels moved.
            sd_t = self._k_trans * abs(d_fwd)
            sd_r = self._k_rot * abs(d_yaw) + self._k_drift * abs(d_fwd)
            if sd_t > 0.0:
                d_fwd += self._rng.gauss(0.0, sd_t)
            if sd_r > 0.0:
                d_yaw += self._rng.gauss(0.0, sd_r)

            mid = self._yaw + 0.5 * d_yaw
            self._x += d_fwd * math.cos(mid) - d_lat * math.sin(mid)
            self._y += d_fwd * math.sin(mid) + d_lat * math.cos(mid)
            self._yaw = angnorm(self._yaw + d_yaw)

        qz, qw = math.sin(0.5 * self._yaw), math.cos(0.5 * self._yaw)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = ODOM_FRAME
        odom.child_frame_id = BASE_FRAME
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = (
            msg.twist.twist.linear.x + self._rng.gauss(0.0, self._k_vlin))
        odom.twist.twist.angular.z = (
            msg.twist.twist.angular.z + self._rng.gauss(0.0, self._k_vang))
        # Diagonal covariance: x/y/yaw uncertain, planar dims well known.
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.0025
        odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1e-6
        odom.pose.covariance[35] = 0.01
        odom.twist.covariance[0] = 0.0025
        odom.twist.covariance[7] = odom.twist.covariance[14] = 1e-6
        odom.twist.covariance[21] = odom.twist.covariance[28] = 1e-6
        odom.twist.covariance[35] = 0.01
        self._wheel_pub.publish(odom)

        if not self._pub_wheel_tf:
            return

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = ODOM_FRAME
        tf.child_frame_id = BASE_FRAME
        tf.transform.translation.x = self._x
        tf.transform.translation.y = self._y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self._tf.sendTransform(tf)

    def _on_ground_truth(self, msg: Odometry) -> None:
        gt = Odometry()
        gt.header.stamp = msg.header.stamp
        gt.header.frame_id = MAP_FRAME
        gt.child_frame_id = BASE_FRAME
        gt.pose = msg.pose
        gt.twist = msg.twist
        self._gt_pub.publish(gt)

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        msg.header.frame_id = DEPTH_CLOUD_FRAME
        self._pc_pub.publish(msg)

    def _on_depth_info(self, msg: CameraInfo) -> None:
        # Ignition's depth_camera reports intrinsics for the wrong resolution
        # (a 320x240/60-deg default), so K does not match the actual 640x480
        # depth image. Rebuild a correct pinhole K from the real image size and
        # the configured horizontal FOV. Depth is rectified, so D = 0.
        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0:
            return
        fx = (w / 2.0) / math.tan(self._depth_hfov / 2.0)
        cx, cy = w / 2.0, h / 2.0
        info = CameraInfo()
        info.header.stamp = msg.header.stamp
        info.header.frame_id = DEPTH_CLOUD_FRAME
        info.height, info.width = h, w
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self._depth_info_pub.publish(info)


def main() -> None:
    rclpy.init()
    node = SimRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
