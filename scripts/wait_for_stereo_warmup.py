#!/usr/bin/env python3
"""Wait until stereo cameras have published enough frames for OpenVINS init."""

from __future__ import annotations

import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class WaitForStereoWarmup(Node):
    def __init__(self, min_frames: int, timeout_sec: float) -> None:
        super().__init__('wait_for_stereo_warmup')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._counts = {'left': 0, 'right': 0}
        self._min = min_frames
        self._timeout = timeout_sec
        self.create_subscription(
            Image, '/camera_left', self._mk('left'), qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera_right', self._mk('right'), qos_profile_sensor_data)

    def _mk(self, key: str):
        def cb(_msg: Image) -> None:
            self._counts[key] += 1
        return cb

    def wait(self) -> int:
        end = time.time() + self._timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if min(self._counts.values()) >= self._min:
                self.get_logger().info(
                    f'Stereo warm: left={self._counts["left"]} '
                    f'right={self._counts["right"]} frames')
                return 0
        self.get_logger().error(
            f'timeout waiting for stereo warm-up '
            f'(left={self._counts["left"]}, right={self._counts["right"]}, '
            f'need>={self._min})')
        return 1


def main() -> None:
    min_frames = int(sys.argv[1]) if len(sys.argv) > 1 else 45
    timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 90.0
    rclpy.init()
    node = WaitForStereoWarmup(min_frames, timeout)
    code = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
