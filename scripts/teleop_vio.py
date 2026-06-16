#!/usr/bin/env python3
"""VIO-friendly keyboard teleop: car-like driving that never rotates in place.

Plain teleop_twist_keyboard lets you spin in place and crank the yaw rate, which
breaks visual-inertial odometry: with little/no translation there is no parallax,
so scale and velocity become unobservable and the filter integrates phantom
motion (we saw the estimate gain 8 m while the robot actually moved 0.4 m). This
node enforces VIO-safe motion instead:

  * caps the yaw rate (W_MAX),
  * forces a minimum forward speed whenever you steer (no in-place rotation),
  * auto-centers the steering when you release the turn keys (drive like a car),
  * publishes /cmd_vel continuously so motion stays smooth.

Keys:
  i / ,      speed up / slow down (forward cruise; ',' can creep slightly reverse)
  j / l      steer left / right  (hold to keep turning; releases back to straight)
  k / space  stop
  q          quit  (then the evaluation runs)
"""

from __future__ import annotations

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

V_MAX = 0.40        # m/s forward cap
V_MIN = -0.20       # m/s reverse cap
V_STEP = 0.05       # m/s per key press
W_MAX = 0.50        # rad/s yaw cap (VIO-safe)
W_TURN = 0.35       # rad/s applied while a steer key is held
V_MIN_TURN = 0.15   # m/s forced forward speed while steering (no spin-in-place)
STEER_HOLD = 0.35   # s; steering re-centers if no turn key within this window


class TeleopVIO(Node):
    def __init__(self) -> None:
        super().__init__('teleop_vio')
        self._pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.v = 0.0
        self.w = 0.0
        self._last_turn = 0.0
        self.quit = False

    def on_key(self, key: str) -> None:
        if key in ('i', 'I'):
            self.v = min(self.v + V_STEP, V_MAX)
        elif key == ',':
            self.v = max(self.v - V_STEP, V_MIN)
        elif key in ('j', 'J'):
            self.w = W_TURN
            self._last_turn = time.time()
        elif key in ('l', 'L'):
            self.w = -W_TURN
            self._last_turn = time.time()
        elif key in ('k', 'K', ' '):
            self.v = 0.0
            self.w = 0.0
        elif key in ('q', 'Q', '\x03'):  # q or Ctrl-C (raw mode -> byte, no signal)
            self.quit = True

    def publish(self) -> tuple[float, float]:
        # Auto-center the steering shortly after the last turn key.
        if time.time() - self._last_turn > STEER_HOLD:
            self.w = 0.0
        v = max(min(self.v, V_MAX), V_MIN)
        w = max(min(self.w, W_MAX), -W_MAX)
        # Never rotate in place: if steering, keep at least V_MIN_TURN forward.
        if abs(w) > 0.05 and 0.0 <= v < V_MIN_TURN:
            v = V_MIN_TURN
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self._pub.publish(tw)
        return v, w


def main() -> None:
    rclpy.init()
    node = TeleopVIO()
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(__doc__)
    print("Driving... (press 'q' to finish)\n")
    try:
        tty.setraw(fd)
        while rclpy.ok() and not node.quit:
            r, _, _ = select.select([sys.stdin], [], [], 0.05)  # ~20 Hz loop
            if r:
                node.on_key(sys.stdin.read(1))
            v, w = node.publish()
            sys.stdout.write(f"\r v={v:+.2f} m/s   w={w:+.2f} rad/s    ")
            sys.stdout.flush()
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node._pub.publish(Twist())  # stop the robot
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("\nteleop_vio stopped.")


if __name__ == '__main__':
    main()
