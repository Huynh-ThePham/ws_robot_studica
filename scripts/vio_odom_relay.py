#!/usr/bin/env python3
"""Convert OpenVINS /ov_msckf/odomimu into /odom + TF odom -> base_footprint."""

from __future__ import annotations

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

ODOM_FRAME = 'odom'
BASE_FRAME = 'base_footprint'
IMU_FRAME = 'imu_link'


def _quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy), 0.0],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx), 0.0],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy), 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])


def _matrix_to_quat(mat: np.ndarray) -> tuple[float, float, float, float]:
    m = mat[:3, :3]
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    return qx, qy, qz, qw


def _pose_to_matrix(pos, quat) -> np.ndarray:
    mat = _quat_to_matrix(quat[0], quat[1], quat[2], quat[3])
    mat[0, 3] = pos[0]
    mat[1, 3] = pos[1]
    mat[2, 3] = pos[2]
    return mat


def _matrix_to_pose(mat: np.ndarray):
    qx, qy, qz, qw = _matrix_to_quat(mat)
    return (float(mat[0, 3]), float(mat[1, 3]), float(mat[2, 3])), (
        float(qx), float(qy), float(qz), float(qw))


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz))


def _yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class VioOdomRelay(Node):
    def __init__(self) -> None:
        super().__init__('vio_odom_relay')
        self.declare_parameter('vio_topic', '/ov_msckf/odomimu')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('align_yaw_to_wheel', False)
        self._T_base_imu: np.ndarray | None = None
        self._wheel_yaw: float | None = None
        self._yaw_fix: float | None = None

        self._tf = TransformBroadcaster(self)
        self._tf_buf = Buffer()
        self._tf_listener = TransformListener(self._tf_buf, self)
        odom_topic = str(self.get_parameter('odom_topic').value)
        self._odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        vio_topic = str(self.get_parameter('vio_topic').value)
        self.create_subscription(Odometry, vio_topic, self._on_vio, 10)
        if bool(self.get_parameter('align_yaw_to_wheel').value):
            wheel_topic = str(self.get_parameter('wheel_odom_topic').value)
            self.create_subscription(Odometry, wheel_topic, self._on_wheel, 10)
        self.create_timer(0.5, self._cache_imu_extrinsic)
        self.get_logger().info(f'Relaying {vio_topic} -> {odom_topic}')

    def _on_wheel(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self._wheel_yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)

    def _cache_imu_extrinsic(self) -> None:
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
        self.get_logger().info(
            f'Cached {BASE_FRAME} <- {IMU_FRAME} for VIO odom relay')

    def _on_vio(self, msg: Odometry) -> None:
        if self._T_base_imu is None:
            self._cache_imu_extrinsic()
        if self._T_base_imu is None:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        T_odom_imu = _pose_to_matrix(
            (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        T_odom_base = T_odom_imu @ np.linalg.inv(self._T_base_imu)

        if bool(self.get_parameter('align_yaw_to_wheel').value):
            t_ob, q_ob = _matrix_to_pose(T_odom_base)
            if self._yaw_fix is None and self._wheel_yaw is not None:
                vio_yaw = _yaw_from_quat(q_ob[0], q_ob[1], q_ob[2], q_ob[3])
                self._yaw_fix = self._wheel_yaw - vio_yaw
                self.get_logger().info(
                    f'Aligned VIO yaw to wheel odom (offset '
                    f'{math.degrees(self._yaw_fix):+.1f} deg)')
            if self._yaw_fix is not None:
                R_fix = _yaw_matrix(self._yaw_fix)
                T_odom_base[:3, :3] = R_fix @ T_odom_base[:3, :3]
                T_odom_base[:3, 3] = R_fix @ T_odom_base[:3, 3]
                t_ob, q_ob = _matrix_to_pose(T_odom_base)
        else:
            t_ob, q_ob = _matrix_to_pose(T_odom_base)

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = ODOM_FRAME
        odom.child_frame_id = BASE_FRAME
        odom.pose.pose.position.x = t_ob[0]
        odom.pose.pose.position.y = t_ob[1]
        odom.pose.pose.position.z = t_ob[2]
        odom.pose.pose.orientation.x = q_ob[0]
        odom.pose.pose.orientation.y = q_ob[1]
        odom.pose.pose.orientation.z = q_ob[2]
        odom.pose.pose.orientation.w = q_ob[3]
        odom.pose.covariance = msg.pose.covariance

        lin = msg.twist.twist.linear
        ang = msg.twist.twist.angular
        R_ob = T_odom_base[:3, :3]
        R_bi = self._T_base_imu[:3, :3]
        v_imu = np.array([lin.x, lin.y, lin.z])
        w_imu = np.array([ang.x, ang.y, ang.z])
        v_base = R_bi.T @ v_imu
        w_base = R_bi.T @ w_imu
        v_odom = R_ob @ v_base
        w_odom = R_ob @ w_base
        odom.twist.twist.linear.x = float(v_odom[0])
        odom.twist.twist.linear.y = float(v_odom[1])
        odom.twist.twist.linear.z = float(v_odom[2])
        odom.twist.twist.angular.x = float(w_odom[0])
        odom.twist.twist.angular.y = float(w_odom[1])
        odom.twist.twist.angular.z = float(w_odom[2])
        odom.twist.covariance = msg.twist.covariance
        self._odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.header.frame_id = ODOM_FRAME
        tf.child_frame_id = BASE_FRAME
        tf.transform.translation.x = t_ob[0]
        tf.transform.translation.y = t_ob[1]
        tf.transform.translation.z = t_ob[2]
        tf.transform.rotation.x = q_ob[0]
        tf.transform.rotation.y = q_ob[1]
        tf.transform.rotation.z = q_ob[2]
        tf.transform.rotation.w = q_ob[3]
        self._tf.sendTransform(tf)


def main() -> None:
    rclpy.init()
    node = VioOdomRelay()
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
