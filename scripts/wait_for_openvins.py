#!/usr/bin/env python3
"""Wait until OpenVINS publishes its first /ov_msckf/odomimu (filter initialized)."""

import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter


class WaitForOpenVins(Node):
    def __init__(self, timeout_sec: float) -> None:
        super().__init__('wait_for_openvins')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._got = False
        self._timeout = timeout_sec
        self.create_subscription(
            Odometry, '/ov_msckf/odomimu', self._on_odom, 10)

    def _on_odom(self, _msg: Odometry) -> None:
        if not self._got:
            self._got = True
            self.get_logger().info('OpenVINS is publishing /ov_msckf/odomimu')

    def wait(self) -> int:
        end = time.time() + self._timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._got:
                return 0
        self.get_logger().error(
            'timeout waiting for OpenVINS (is run_subscribe_msckf running?)')
        return 1


def main() -> None:
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    rclpy.init()
    node = WaitForOpenVins(timeout)
    code = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
