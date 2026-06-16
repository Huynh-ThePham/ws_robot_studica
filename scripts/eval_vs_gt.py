#!/usr/bin/env python3
"""Record /odom, /wheel_odom, /wheel_imu_odom vs /ground_truth/odom while driving."""

from __future__ import annotations

import argparse
import math
import statistics
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_deg(q) -> float:
    return math.degrees(
        math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
    )


def pose(msg: Odometry) -> tuple[float, float, float]:
    p = msg.pose.pose.position
    return p.x, p.y, yaw_deg(msg.pose.pose.orientation)


class EvalVsGt(Node):
    def __init__(self) -> None:
        super().__init__('eval_vs_gt')
        self._gt: Odometry | None = None
        self._vio_err_xy: list[float] = []
        self._vio_err_yaw: list[float] = []
        self._wheel_err_xy: list[float] = []
        self._wheel_err_yaw: list[float] = []
        self._ekf_err_xy: list[float] = []
        self._ekf_err_yaw: list[float] = []
        self._last_vio = None
        self._last_wheel = None
        self._last_ekf = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10)
        self.create_subscription(Odometry, '/odom', self._on_vio, 10)
        self.create_subscription(Odometry, '/wheel_odom', self._on_wheel, 10)
        self.create_subscription(Odometry, '/wheel_imu_odom', self._on_ekf, 10)

    def _on_gt(self, msg: Odometry) -> None:
        self._gt = msg
        self._update()

    def _on_vio(self, msg: Odometry) -> None:
        self._last_vio = msg
        self._update()

    def _on_wheel(self, msg: Odometry) -> None:
        self._last_wheel = msg
        self._update()

    def _on_ekf(self, msg: Odometry) -> None:
        self._last_ekf = msg
        self._update()

    def _track_err(self, last: Odometry, xy: list[float], yaw: list[float]) -> None:
        gx, gy, gyaw = pose(self._gt)
        x, y, yaws = pose(last)
        xy.append(math.hypot(x - gx, y - gy))
        dy = yaws - gyaw
        while dy > 180:
            dy -= 360
        while dy < -180:
            dy += 360
        yaw.append(abs(dy))

    def _update(self) -> None:
        if self._gt is None:
            return
        if self._last_vio is not None:
            self._track_err(self._last_vio, self._vio_err_xy, self._vio_err_yaw)
        if self._last_wheel is not None:
            self._track_err(self._last_wheel, self._wheel_err_xy, self._wheel_err_yaw)
        if self._last_ekf is not None:
            self._track_err(self._last_ekf, self._ekf_err_xy, self._ekf_err_yaw)

    def report(self) -> int:
        ok = True
        if self._gt is None:
            print('FAIL  no /ground_truth/odom')
            return 1

        gx, gy, gyaw = pose(self._gt)
        print(f'GT now:               x={gx:+.3f} y={gy:+.3f} yaw={gyaw:+.1f} deg')

        for label, last, xy, yaw in (
            ('OpenVINS /odom', self._last_vio, self._vio_err_xy, self._vio_err_yaw),
            ('EKF /wheel_imu_odom', self._last_ekf, self._ekf_err_xy, self._ekf_err_yaw),
            ('Wheel /wheel_odom', self._last_wheel, self._wheel_err_xy, self._wheel_err_yaw),
        ):
            if last is None:
                print(f'{label:22s} MISSING')
                ok = False
                continue
            x, y, y = pose(last)
            print(f'{label:22s} x={x:+.3f} y={y:+.3f} yaw={y:+.1f} deg')
            print(
                f'  vs GT now:          dxy={math.hypot(x-gx, y-gy):.3f} m  '
                f'dyaw={y-gyaw:+.1f} deg'
            )
            if len(xy) >= 2:
                print(
                    f'  session mean:       dxy={statistics.mean(xy):.3f} m  '
                    f'|dyaw|={statistics.mean(yaw):.2f} deg  (n={len(xy)})'
                )
                print(
                    f'  session max:        dxy={max(xy):.3f} m  '
                    f'|dyaw|={max(yaw):.2f} deg'
                )
        return 0 if ok else 1


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--duration', type=float, default=0.0,
        help='Record seconds (0 = run until Ctrl+C)',
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = EvalVsGt()
    try:
        if args.duration <= 0:
            print('Recording vs GT... Ctrl+C to stop and report.')
            rclpy.spin(node)
        else:
            end = time.time() + args.duration
            while time.time() < end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        rc = node.report()
    except KeyboardInterrupt:
        rc = node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
