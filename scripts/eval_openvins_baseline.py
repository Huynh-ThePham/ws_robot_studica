#!/usr/bin/env python3
"""Benchmark raw OpenVINS (/ov_msckf/odomimu) vs GT — no wheel yaw alignment."""

from __future__ import annotations

import argparse
import math
import statistics
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from vio_odom_relay import BASE_FRAME, IMU_FRAME, _matrix_to_pose, _pose_to_matrix

VIO_TOPIC = '/ov_msckf/odomimu'
GT_TOPIC = '/ground_truth/odom'


def yaw_deg(q) -> float:
    return math.degrees(
        math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
    )


def pose_xy_yaw(msg: Odometry) -> tuple[float, float, float]:
    p = msg.pose.pose.position
    return p.x, p.y, yaw_deg(msg.pose.pose.orientation)


class EvalOpenVinsBaseline(Node):
    def __init__(self) -> None:
        super().__init__('eval_openvins_baseline')
        self._gt: Odometry | None = None
        self._last_vio_base: tuple[float, float, float] | None = None
        self._err_xy: list[float] = []
        self._err_yaw: list[float] = []
        self._T_base_imu: np.ndarray | None = None
        self._tf_buf = Buffer()
        self._tf_listener = TransformListener(self._tf_buf, self)
        self.create_subscription(Odometry, GT_TOPIC, self._on_gt, 10)
        self.create_subscription(Odometry, VIO_TOPIC, self._on_vio, 10)
        self.create_timer(0.5, self._cache_extrinsic)

    def _cache_extrinsic(self) -> None:
        if self._T_base_imu is not None:
            return
        try:
            tf = self._tf_buf.lookup_transform(
                BASE_FRAME, IMU_FRAME, Time(), timeout=Duration(seconds=0.2))
        except Exception:
            return
        t = tf.transform.translation
        r = tf.transform.rotation
        self._T_base_imu = _pose_to_matrix(
            (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def _on_gt(self, msg: Odometry) -> None:
        self._gt = msg
        self._update()

    def _on_vio(self, msg: Odometry) -> None:
        if self._T_base_imu is None:
            self._cache_extrinsic()
        if self._T_base_imu is None:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        T_odom_imu = _pose_to_matrix(
            (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        T_odom_base = T_odom_imu @ np.linalg.inv(self._T_base_imu)
        t_ob, q_ob = _matrix_to_pose(T_odom_base)
        self._last_vio_base = (
            t_ob[0], t_ob[1],
            math.degrees(
                math.atan2(
                    2.0 * (q_ob[3] * q_ob[2] + q_ob[0] * q_ob[1]),
                    1.0 - 2.0 * (q_ob[1] * q_ob[1] + q_ob[2] * q_ob[2]),
                )
            ),
        )
        self._update()

    def _update(self) -> None:
        if self._gt is None or self._last_vio_base is None:
            return
        gx, gy, gyaw = pose_xy_yaw(self._gt)
        x, y, yaws = self._last_vio_base
        self._err_xy.append(math.hypot(x - gx, y - gy))
        dy = yaws - gyaw
        while dy > 180:
            dy -= 360
        while dy < -180:
            dy += 360
        self._err_yaw.append(abs(dy))

    def report(self) -> int:
        if self._gt is None:
            print('FAIL  no /ground_truth/odom')
            return 1
        if self._last_vio_base is None:
            print(f'FAIL  no {VIO_TOPIC} (is OpenVINS running?)')
            return 1

        gx, gy, gyaw = pose_xy_yaw(self._gt)
        x, y, yaws = self._last_vio_base
        print('OpenVINS baseline (raw /ov_msckf/odomimu -> base_footprint, no wheel yaw fix)')
        print(f'GT now:               x={gx:+.3f} y={gy:+.3f} yaw={gyaw:+.1f} deg')
        print(f'OpenVINS now:         x={x:+.3f} y={y:+.3f} yaw={yaws:+.1f} deg')
        print(
            f'  vs GT now:          dxy={math.hypot(x-gx, y-gy):.3f} m  '
            f'dyaw={yaws-gyaw:+.1f} deg'
        )
        if len(self._err_xy) >= 2:
            print(
                f'  session mean:       dxy={statistics.mean(self._err_xy):.3f} m  '
                f'|dyaw|={statistics.mean(self._err_yaw):.2f} deg  (n={len(self._err_xy)})'
            )
            print(
                f'  session max:        dxy={max(self._err_xy):.3f} m  '
                f'|dyaw|={max(self._err_yaw):.2f} deg'
            )
        return 0


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--duration', type=float, default=0.0,
        help='Record seconds (0 = run until Ctrl+C)',
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = EvalOpenVinsBaseline()
    try:
        if args.duration <= 0:
            print(f'Recording {VIO_TOPIC} vs GT... Ctrl+C to stop and report.')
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
