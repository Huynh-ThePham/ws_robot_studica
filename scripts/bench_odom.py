#!/usr/bin/env python3
"""Quick benchmark: /odom (OpenVINS) vs /wheel_odom vs /ground_truth/odom."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Bench(Node):
    def __init__(self) -> None:
        super().__init__('bench_odom')
        self._last = {}
        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        for topic, key in (
            ('/odom', 'odom'),
            ('/wheel_odom', 'wheel'),
            ('/ground_truth/odom', 'gt'),
        ):
            self.create_subscription(
                Odometry, topic, self._mk(key), 10)

    def _mk(self, key):
        def cb(msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.degrees(
                math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
            self._last[key] = (p.x, p.y, yaw)
        return cb

    def drive(self, linear_x: float, angular_z: float, duration: float) -> None:
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        stop = Twist()
        end = time.time() + duration
        while time.time() < end and rclpy.ok():
            self._pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)
        self._pub.publish(stop)
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)

    def report(self) -> int:
        ok = True
        for key, label in (
            ('odom', '/odom'),
            ('wheel', '/wheel_odom'),
            ('gt', '/ground_truth/odom'),
        ):
            if key not in self._last:
                print(f'{label:22s} MISSING')
                ok = False
                continue
            x, y, yaw = self._last[key]
            print(f'{label:22s} x={x:+.3f} y={y:+.3f} yaw={yaw:+.1f}')

        if 'odom' in self._last and 'gt' in self._last:
            o, g = self._last['odom'], self._last['gt']
            print(
                f'OpenVINS vs GT:       dxy={math.hypot(o[0]-g[0], o[1]-g[1]):.3f} m  '
                f'dyaw={o[2]-g[2]:+.1f} deg')
        if 'wheel' in self._last and 'gt' in self._last:
            w, g = self._last['wheel'], self._last['gt']
            print(
                f'Wheel odom vs GT:     dxy={math.hypot(w[0]-g[0], w[1]-g[1]):.3f} m  '
                f'dyaw={w[2]-g[2]:+.1f} deg')
        return 0 if ok else 1


def main() -> None:
    rclpy.init()
    node = Bench()
    try:
        node.drive(0.35, 0.0, 4.0)
        node.drive(0.25, 0.35, 4.0)
        sys.exit(node.report())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
