#!/usr/bin/env python3
"""Wait until core simulation topics are available (use_sim_time required)."""

import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, JointState, LaserScan, PointCloud2


class WaitForSim(Node):
    def __init__(self, timeout_sec: float):
        super().__init__('wait_for_sim')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._pending = {
            '/clock': False,
            '/scan': False,
            '/odom_gz': False,
            '/joint_states': False,
            '/imu': False,
            '/camera_left': False,
            '/camera_right': False,
            '/depth_camera/points_gz': False,
        }
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_gz', self._on_odom, 10)
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera_left', self._on_cam_left, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera_right', self._on_cam_right, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, '/depth_camera/points_gz', self._on_cloud, qos_profile_sensor_data)
        self._timeout = timeout_sec

    def _mark(self, topic: str) -> None:
        if topic in self._pending and not self._pending[topic]:
            self._pending[topic] = True
            self.get_logger().info(f'received {topic}')

    def _on_clock(self, _msg: Clock) -> None:
        self._mark('/clock')

    def _on_scan(self, _msg: LaserScan) -> None:
        self._mark('/scan')

    def _on_odom(self, _msg: Odometry) -> None:
        self._mark('/odom_gz')

    def _on_joint_states(self, _msg: JointState) -> None:
        self._mark('/joint_states')

    def _on_imu(self, _msg: Imu) -> None:
        self._mark('/imu')

    def _on_cam_left(self, _msg: Image) -> None:
        self._mark('/camera_left')

    def _on_cam_right(self, _msg: Image) -> None:
        self._mark('/camera_right')

    def _on_cloud(self, _msg: PointCloud2) -> None:
        self._mark('/depth_camera/points_gz')

    def wait(self) -> int:
        import time
        end = time.time() + self._timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(self._pending.values()):
                self.get_logger().info('all simulation topics ready')
                return 0
        missing = [t for t, ok in self._pending.items() if not ok]
        self.get_logger().error(f'timeout; missing: {", ".join(missing)}')
        return 1


def main() -> None:
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    node = WaitForSim(timeout)
    code = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
