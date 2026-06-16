#!/usr/bin/env python3
"""Preflight: block until the sim + VIO stack is ready for navigation.launch.py.

Checks topics and TF required by RTAB-Map (stereo + scan + VIO odom) and Nav2
(LiDAR + depth point cloud). Run from navigation.sh before starting SLAM/Nav2.

Exit 0 when ready, 1 on timeout.
"""

from __future__ import annotations

import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener

# Topics that must have published at least once.
TOPICS = (
  '/clock',
  '/scan',
  '/imu',
  '/camera_left',
  '/camera_right',
  '/camera_left/camera_info',
  '/camera_right/camera_info',
  '/ov_msckf/odomimu',
  '/odom',
  '/depth_camera/points',
)

# TF pairs needed by stereo relay, RTAB-Map, and Nav2 depth layer.
TF_PAIRS = (
  ('odom', 'base_footprint'),
  ('base_footprint', 'lidar_link'),
  ('base_footprint', 'depth_camera_link'),
  ('camera_left_optical_frame', 'camera_right_optical_frame'),
)


class WaitForNavReady(Node):
    def __init__(self, timeout_sec: float) -> None:
        super().__init__('wait_for_nav_ready')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._timeout = timeout_sec
        self._seen: dict[str, bool] = {t: False for t in TOPICS}
        self._tf_buf = Buffer(cache_time=Duration(seconds=30.0))
        self._tf_listener = TransformListener(self._tf_buf, self)

        self.create_subscription(
            LaserScan, '/scan', lambda _: self._mark('/scan'), qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu', lambda _: self._mark('/imu'), qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, '/depth_camera/points',
            lambda _: self._mark('/depth_camera/points'), qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera_left', lambda _: self._mark('/camera_left'), 10)
        self.create_subscription(
            Image, '/camera_right', lambda _: self._mark('/camera_right'), 10)
        self.create_subscription(
            CameraInfo, '/camera_left/camera_info',
            lambda _: self._mark('/camera_left/camera_info'), 10)
        self.create_subscription(
            CameraInfo, '/camera_right/camera_info',
            lambda _: self._mark('/camera_right/camera_info'), 10)
        self.create_subscription(
            Odometry, '/ov_msckf/odomimu',
            lambda _: self._mark('/ov_msckf/odomimu'), 10)
        self.create_subscription(
            Odometry, '/odom', lambda _: self._mark('/odom'), 10)

    def _mark(self, topic: str) -> None:
        if not self._seen.get(topic):
            self._seen[topic] = True
            self.get_logger().info(f'ready: {topic}')

    def _topics_ok(self) -> bool:
        missing = [t for t, ok in self._seen.items() if not ok]
        if missing:
            self.get_logger().info(
                f'waiting for topics: {", ".join(missing)}',
                throttle_duration_sec=3.0)
            return False
        return True

    def _tf_ok(self) -> bool:
        stamp = Time()
        timeout = Duration(seconds=0.5)
        for parent, child in TF_PAIRS:
            if not self._tf_buf.can_transform(parent, child, stamp, timeout=timeout):
                self.get_logger().info(
                    f'waiting for TF: {parent} -> {child}',
                    throttle_duration_sec=3.0)
                return False
        return True

    def wait(self) -> int:
        end = time.time() + self._timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            # use_sim_time: the clock is live once sim time has advanced past 0.
            if self.get_clock().now().nanoseconds > 0:
                self._mark('/clock')
            if self._topics_ok() and self._tf_ok():
                self.get_logger().info('navigation preflight PASSED')
                return 0
        missing = [t for t, ok in self._seen.items() if not ok]
        self.get_logger().error(
            f'navigation preflight FAILED (timeout {self._timeout:.0f}s). '
            f'Missing topics: {missing or "none"}. '
            'Start terminal 1 with: bash scripts/start_autonomy.sh')
        return 1


def main() -> None:
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 180.0
    rclpy.init()
    node = WaitForNavReady(timeout)
    code = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
