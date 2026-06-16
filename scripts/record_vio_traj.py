#!/usr/bin/env python3
"""Record the OpenVINS estimate + ground truth as TUM trajectories for ov_eval/evo.

Subscriptions:
  /ov_msckf/odomimu  (global -> imu_link)    raw OpenVINS output
  /ground_truth/odom (map -> base_footprint) simulator truth (from sim_relay.py)

The estimate is transformed from the IMU frame into base_footprint using the
static TF base_footprint -> imu_link, so the estimate and the ground truth
describe the SAME body frame and differ only by a constant world transform --
exactly the gauge freedom (origin + yaw) that ov_eval/evo trajectory alignment
(posyaw / se3) removes. This is what makes the comparison a fair VIO baseline,
unlike comparing the raw, unaligned poses.

Outputs (TUM format 'timestamp tx ty tz qx qy qz qw', simulator-time stamps):
  <out>/est.txt   OpenVINS estimate expressed in base_footprint
  <out>/gt.txt    ground-truth base_footprint pose
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

# Reuse the proven SE(3) helpers + frame names from the VIO odom relay.
from vio_odom_relay import BASE_FRAME, IMU_FRAME, _matrix_to_pose, _pose_to_matrix

EST_TOPIC = '/ov_msckf/odomimu'
GT_TOPIC = '/ground_truth/odom'


def _stamp_s(msg: Odometry) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _tum_line(ts: float, t, q) -> str:
    return (f'{ts:.9f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} '
            f'{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}')


class TrajRecorder(Node):
    def __init__(self, out_dir: str) -> None:
        super().__init__('record_vio_traj')
        self._out_dir = out_dir
        self._T_base_imu: np.ndarray | None = None
        self._est: list[str] = []
        self._gt: list[str] = []
        self._tf_buf = Buffer()
        self._tf_listener = TransformListener(self._tf_buf, self)
        self.create_subscription(Odometry, EST_TOPIC, self._on_est, 50)
        self.create_subscription(Odometry, GT_TOPIC, self._on_gt, 50)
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
        self._T_base_imu = _pose_to_matrix((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
        self.get_logger().info(f'Cached {BASE_FRAME} <- {IMU_FRAME} extrinsic')

    def _on_est(self, msg: Odometry) -> None:
        if self._T_base_imu is None:
            self._cache_extrinsic()
        if self._T_base_imu is None:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t_gb = _pose_to_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        t_gbase = t_gb @ np.linalg.inv(self._T_base_imu)
        t, quat = _matrix_to_pose(t_gbase)
        self._est.append(_tum_line(_stamp_s(msg), t, quat))

    def _on_gt(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._gt.append(_tum_line(_stamp_s(msg), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))

    def save(self) -> None:
        os.makedirs(self._out_dir, exist_ok=True)
        header = '# timestamp tx ty tz qx qy qz qw\n'
        for name, rows in (('est.txt', self._est), ('gt.txt', self._gt)):
            path = os.path.join(self._out_dir, name)
            with open(path, 'w') as f:
                f.write(header)
                if rows:
                    f.write('\n'.join(rows) + '\n')
            print(f'Wrote {len(rows)} poses -> {path}')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default='/tmp/ov_baseline')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='Record seconds (0 = until Ctrl+C / shutdown)')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = TrajRecorder(args.out)
    print(f'Recording {EST_TOPIC} + {GT_TOPIC} -> {args.out} '
          f'(duration={args.duration or "until stopped"})')
    try:
        if args.duration <= 0:
            rclpy.spin(node)
        else:
            end = time.time() + args.duration
            while rclpy.ok() and time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
