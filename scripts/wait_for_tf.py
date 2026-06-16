#!/usr/bin/env python3
"""Block until the odom TF tree is ready for RViz."""

import sys

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


FRAMES = (
    'base_footprint',
    'base_link',
    'wheel_front_left',
    'wheel_front_right',
    'wheel_rear_left',
    'wheel_rear_right',
    'lidar_link',
)


class WaitForTf(Node):
    def __init__(self, timeout_sec: float):
        super().__init__('wait_for_tf')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self._buffer = Buffer(cache_time=Duration(seconds=30.0))
        self._listener = TransformListener(self._buffer, self)
        self._timeout = timeout_sec

    def wait(self) -> int:
        import time
        end = time.time() + self._timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds == 0:
                continue
            if self._ready():
                self.get_logger().info('TF tree ready (odom -> wheels + sensors)')
                return 0
        self.get_logger().error('timeout waiting for odom TF tree')
        return 1

    def _ready(self) -> bool:
        # Use latest available transform; get_clock().now() can be ahead of the
        # most recent TF stamp and causes false negatives during sim-time playback.
        stamp = Time()
        timeout = Duration(seconds=0.5)
        for frame in FRAMES:
            if not self._buffer.can_transform('odom', frame, stamp, timeout=timeout):
                self.get_logger().info(
                    f'waiting for TF: odom -> {frame}', throttle_duration_sec=2.0)
                return False
        return True


def main() -> None:
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    node = WaitForTf(timeout)
    code = node.wait()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
