#!/usr/bin/env python3

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP = """
Hold-to-drive keyboard teleop for simulation.

Keys:
  w / i : forward
  s / , : backward
  a / j : turn left
  d / l : turn right
  q / u : forward-left arc
  e / o : forward-right arc
  . / < : backward-left arc
  m / > : backward-right arc
  space / k : stop now
  z / x : decrease / increase linear speed
  c / v : decrease / increase angular speed
  CTRL-C : quit

Notes:
  - This node republishes the active command at a fixed rate.
  - If no key repeat arrives within the deadman timeout, it auto-stops.
  - It feels much closer to "hold to move, release to stop" than
    teleop_twist_keyboard, but still depends on terminal key repeat.
  - When already moving, a/j and d/l steer while keeping the current
    forward/backward speed instead of forcing an in-place turn.
"""


class ManualKeyDrive(Node):
    def __init__(self):
        super().__init__("manual_keydrive")

        self.declare_parameter("linear_speed", 0.35)
        self.declare_parameter("angular_speed", 1.6)
        self.declare_parameter("deadman_timeout_sec", 0.35)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.deadman_timeout_sec = float(self.get_parameter("deadman_timeout_sec").value)
        self.publish_rate_hz = max(5.0, float(self.get_parameter("publish_rate_hz").value))

        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self._current_linear = 0.0
        self._current_angular = 0.0
        self._last_input_time = 0.0
        self._last_published_zero = False

        self.get_logger().info(
            "ManualKeyDrive ready: linear=%.2f angular=%.2f deadman=%.2fs"
            % (self.linear_speed, self.angular_speed, self.deadman_timeout_sec)
        )

    def _publish(self, linear_x: float, angular_z: float):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.pub.publish(twist)

    def _set_motion(self, linear_x: float, angular_z: float):
        self._current_linear = float(linear_x)
        self._current_angular = float(angular_z)
        self._last_input_time = time.monotonic()
        self._last_published_zero = False

    def _stop(self):
        self._current_linear = 0.0
        self._current_angular = 0.0
        self._publish(0.0, 0.0)
        self._last_published_zero = True

    def _is_recently_moving(self) -> bool:
        return (
            abs(self._current_linear) > 1e-4
            and (time.monotonic() - self._last_input_time) <= self.deadman_timeout_sec
        )

    def _process_key(self, key: str) -> bool:
        if key in ("\x03",):
            return False

        if key in (" ", "k"):
            self._stop()
            return True

        if key in ("z",):
            self.linear_speed = max(0.05, self.linear_speed * 0.9)
            print("linear_speed=%.2f angular_speed=%.2f" % (self.linear_speed, self.angular_speed))
            return True

        if key in ("x",):
            self.linear_speed = min(1.5, self.linear_speed * 1.1)
            print("linear_speed=%.2f angular_speed=%.2f" % (self.linear_speed, self.angular_speed))
            return True

        if key in ("c",):
            self.angular_speed = max(0.2, self.angular_speed * 0.9)
            print("linear_speed=%.2f angular_speed=%.2f" % (self.linear_speed, self.angular_speed))
            return True

        if key in ("v",):
            self.angular_speed = min(4.0, self.angular_speed * 1.1)
            print("linear_speed=%.2f angular_speed=%.2f" % (self.linear_speed, self.angular_speed))
            return True

        bindings = {
            "w": (1.0, 0.0),
            "i": (1.0, 0.0),
            "s": (-1.0, 0.0),
            ",": (-1.0, 0.0),
            "q": (0.8, 0.8),
            "u": (0.8, 0.8),
            "e": (0.8, -0.8),
            "o": (0.8, -0.8),
            ".": (-0.8, 0.8),
            "<": (-0.8, 0.8),
            "m": (-0.8, -0.8),
            ">": (-0.8, -0.8),
        }

        if key in ("a", "j", "d", "l"):
            angular_sign = 1.0 if key in ("a", "j") else -1.0
            if self._is_recently_moving():
                self._set_motion(self._current_linear, angular_sign * self.angular_speed)
            else:
                self._set_motion(0.0, angular_sign * self.angular_speed)
            return True

        if key not in bindings:
            return True

        linear_scale, angular_scale = bindings[key]
        self._set_motion(linear_scale * self.linear_speed, angular_scale * self.angular_speed)
        return True

    def run(self):
        old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        print(HELP)
        print(
            "current speeds: linear=%.2f angular=%.2f deadman=%.2fs"
            % (self.linear_speed, self.angular_speed, self.deadman_timeout_sec)
        )

        try:
            period = 1.0 / self.publish_rate_hz
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.0)
                ready, _, _ = select.select([sys.stdin], [], [], period)
                now = time.monotonic()

                if ready:
                    key = sys.stdin.read(1)
                    if not self._process_key(key):
                        break

                if (now - self._last_input_time) <= self.deadman_timeout_sec:
                    self._publish(self._current_linear, self._current_angular)
                    self._last_published_zero = False
                elif not self._last_published_zero:
                    self._stop()
        finally:
            self._stop()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def main():
    rclpy.init()
    node = ManualKeyDrive()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
