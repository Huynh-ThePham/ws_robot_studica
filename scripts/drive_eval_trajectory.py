#!/usr/bin/env python3
"""Drive a smooth, VIO-friendly closed loop for an evaluable OpenVINS trajectory.

The robot drives a "stadium" / oval (two straights joined by two 180 deg arcs),
moving CONTINUOUSLY -- no in-place rotations and no full stops. This matters a
lot for visual-inertial odometry: during a pure in-place turn the stereo pair
gets no translational parallax, so scale/velocity become unobservable and the
filter diverges. Keeping a forward velocity through every turn preserves
parallax and feature tracks, which is how VIO is meant to be exercised.

The oval closes on itself (net 360 deg over two 180 deg arcs in the same
direction), so the robot returns near the start and accumulated drift shows up
directly in the ATE/RPE. Default geometry: ~1.2 m turn radius, ~38 m of path,
which populates the ov_eval RPE segments (8/16/24/32 m).
"""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class DriveLoop(Node):
    def __init__(self) -> None:
        super().__init__('drive_eval_trajectory')
        # Warm-up: get moving smoothly before the measured loop.
        self.declare_parameter('settle_sec', 2.0)
        self.declare_parameter('warmup_vx', 0.30)
        self.declare_parameter('warmup_sec', 3.0)
        # Stadium / oval loop (smooth arcs, continuous motion).
        self.declare_parameter('cruise_vx', 0.36)   # forward speed (<= 0.5 m/s)
        self.declare_parameter('straight_sec', 7.0)  # straight-leg duration
        self.declare_parameter('turn_wz', 0.30)      # arc yaw rate (rad/s) -> r = vx/wz
        self.declare_parameter('num_laps', 3)
        # Safety geofence: if ground truth leaves this +/-box (m), stop and abort.
        # The vio_eval world has no obstacle within +/-5 m, so this guarantees the
        # robot can never reach a pillar (r=5 m) or wall (+/-6.5 m).
        self.declare_parameter('safe_limit', 4.5)
        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._x = 0.0
        self._y = 0.0
        self._have_gt = False
        self._abort = False
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10)

    def _on_gt(self, msg: Odometry) -> None:
        self._x = msg.pose.pose.position.x
        self._y = msg.pose.pose.position.y
        self._have_gt = True

    def _fence_breached(self) -> bool:
        limit = float(self._g('safe_limit'))
        if self._have_gt and (abs(self._x) > limit or abs(self._y) > limit):
            self.get_logger().error(
                f'GEOFENCE: ground truth ({self._x:.2f}, {self._y:.2f}) outside '
                f'+/-{limit:.1f} m -- stopping the robot for safety')
            self._abort = True
            return True
        return False

    def _drive(self, vx: float, wz: float, dur: float) -> None:
        tw = Twist()
        tw.linear.x = float(vx)
        tw.angular.z = float(wz)
        end = time.time() + dur
        while time.time() < end and rclpy.ok() and not self._abort:
            self._pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._fence_breached():
                break

    def _stop(self) -> None:
        self._pub.publish(Twist())
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.02)

    def _g(self, name: str):
        return self.get_parameter(name).value

    def run(self) -> None:
        settle = float(self._g('settle_sec'))
        warmup_vx = float(self._g('warmup_vx'))
        warmup_sec = float(self._g('warmup_sec'))
        cruise_vx = float(self._g('cruise_vx'))
        straight_sec = float(self._g('straight_sec'))
        turn_wz = float(self._g('turn_wz'))
        num_laps = int(self._g('num_laps'))
        turn_sec = math.pi / turn_wz  # 180 deg arc
        arc_r = cruise_vx / turn_wz
        straight_m = cruise_vx * straight_sec
        lap_m = 2.0 * straight_m + 2.0 * math.pi * arc_r

        self.get_logger().info(
            f'Warm-up: settle {settle:.1f}s + forward {warmup_vx:.2f} m/s')
        self._drive(0.0, 0.0, settle)
        self._drive(warmup_vx, 0.0, warmup_sec)

        self.get_logger().info(
            f'Stadium loop: {num_laps} laps, r={arc_r:.2f} m, straight={straight_m:.2f} m, '
            f'~{num_laps * lap_m:.1f} m total (continuous, no in-place turns)')
        for lap in range(num_laps):
            if self._abort or not rclpy.ok():
                break
            self._drive(cruise_vx, 0.0, straight_sec)
            self._drive(cruise_vx, turn_wz, turn_sec)
            self._drive(cruise_vx, 0.0, straight_sec)
            self._drive(cruise_vx, turn_wz, turn_sec)
            self.get_logger().info(f'  lap {lap + 1}/{num_laps} complete')
        self._stop()
        if self._abort:
            self.get_logger().warn('Drive ABORTED by geofence -- robot kept safe')
        else:
            self.get_logger().info('Drive complete')


def main() -> None:
    rclpy.init()
    node = DriveLoop()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
