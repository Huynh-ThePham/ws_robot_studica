#!/usr/bin/env python3
"""Excitation sequence so OpenVINS dynamic init resolves yaw and metric scale.

Default: one settle/rotate/forward sequence (legacy behaviour).

--loop mode (recommended for the autonomy stack): keep exciting the robot with
gentle forward arcs (continuous translation = visual parallax) until OpenVINS
publishes /ov_msckf/odomimu, then stop. This is far more robust than a one-shot
wiggle, which fails if the filter misses that single motion window and then sits
still (no parallax -> dynamic init never triggers). Arcs alternate direction so
the robot stays near its start.
"""

import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class InitMotion(Node):
    def __init__(self) -> None:
        super().__init__('openvins_init_motion')
        self.declare_parameter('settle_sec', 4.0)
        self.declare_parameter('rotate_wz', 0.45)
        self.declare_parameter('rotate_sec', 2.5)
        self.declare_parameter('forward_vx', 0.30)
        self.declare_parameter('forward_sec', 2.5)
        # --loop mode params
        self.declare_parameter('loop_timeout', 90.0)
        self.declare_parameter('loop_vx', 0.28)
        self.declare_parameter('loop_wz', 0.40)
        self.declare_parameter('loop_arc_sec', 2.0)
        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._vio_up = False
        self.create_subscription(
            Odometry, '/ov_msckf/odomimu', self._on_vio, 10)

    def _on_vio(self, _msg: Odometry) -> None:
        self._vio_up = True

    def _drive(self, linear_x: float, angular_z: float, duration: float,
               stop_on_vio: bool = False) -> None:
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        stop = Twist()
        end = time.time() + duration
        while time.time() < end and rclpy.ok():
            self._pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)
            if stop_on_vio and self._vio_up:
                break
        self._pub.publish(stop)
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_loop(self) -> int:
        """Excite with alternating forward arcs until VIO inits or timeout."""
        timeout = float(self.get_parameter('loop_timeout').value)
        vx = float(self.get_parameter('loop_vx').value)
        wz = float(self.get_parameter('loop_wz').value)
        arc = float(self.get_parameter('loop_arc_sec').value)
        self.get_logger().info(
            f'loop init: forward arcs vx={vx:.2f} wz=+/-{wz:.2f} until VIO up '
            f'(timeout {timeout:.0f}s)')
        # brief settle so feature tracks warm up
        self._drive(0.0, 0.0, 1.5, stop_on_vio=True)
        end = time.time() + timeout
        direction = 1.0
        while time.time() < end and rclpy.ok() and not self._vio_up:
            # forward arc one way, then the other -> continuous translation,
            # net displacement stays small (robot loiters near its start).
            self._drive(vx, direction * wz, arc, stop_on_vio=True)
            self._drive(vx, -direction * wz, arc, stop_on_vio=True)
            direction *= -1.0
        if self._vio_up:
            self.get_logger().info('VIO initialized; stopping init motion')
            return 0
        self.get_logger().error('loop init timeout: VIO did not initialize')
        return 1

    def run(self) -> None:
        settle = float(self.get_parameter('settle_sec').value)
        rw = float(self.get_parameter('rotate_wz').value)
        rs = float(self.get_parameter('rotate_sec').value)
        fv = float(self.get_parameter('forward_vx').value)
        fs = float(self.get_parameter('forward_sec').value)
        self.get_logger().info(f'Phase 0: settle {settle:.1f}s (feature warm-up)')
        self._drive(0.0, 0.0, settle)
        self.get_logger().info(f'Phase 1: rotate wz={rw:.2f} for {rs:.1f}s')
        self._drive(0.0, rw, rs)
        self.get_logger().info(f'Phase 2: forward vx={fv:.2f} for {fs:.1f}s')
        self._drive(fv, 0.0, fs)
        self.get_logger().info('OpenVINS init motion complete')


def main() -> None:
    loop = '--loop' in sys.argv
    rclpy.init()
    node = InitMotion()
    code = 0
    try:
        if loop:
            code = node.run_loop()
        else:
            node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
