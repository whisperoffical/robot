#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Empty, String

from malt_interfaces import MaltInterfaces as Ifc


class AlignController(Node):
    """
    Simple left/right range-based alignment controller.

    - Enable signal: /malt_align_enable (std_msgs/Bool)
    - Done signal:   /malt_align_done   (std_msgs/Empty)
    - Input:         /align_left/range, /align_right/range
    - Output:        /cmd_vel
    """

    def __init__(self):
        super().__init__("align_controller")

        # Launch may inject parameters (notably use_sim_time) before node init.
        # Guard declarations to avoid ParameterAlreadyDeclaredException in Foxy.
        def declare_if_missing(name, default_value):
            if not self.has_parameter(name):
                self.declare_parameter(name, default_value)

        declare_if_missing("use_sim_time", True)
        declare_if_missing("kp_yaw", 3.0)
        declare_if_missing("max_yaw", 0.8)
        declare_if_missing("yaw_sign", 1.0)
        declare_if_missing("kp_forward", 0.8)
        declare_if_missing("max_forward", 0.12)
        declare_if_missing("target_distance", 0.55)
        declare_if_missing("distance_tolerance", 0.08)
        declare_if_missing("diff_tolerance", 0.02)
        declare_if_missing("stable_time_sec", 1.0)
        declare_if_missing("sensor_timeout_sec", 0.8)
        declare_if_missing("control_rate_hz", 20.0)

        self.kp_yaw = float(self.get_parameter("kp_yaw").value)
        self.max_yaw = float(self.get_parameter("max_yaw").value)
        self.yaw_sign = float(self.get_parameter("yaw_sign").value)
        self.kp_forward = float(self.get_parameter("kp_forward").value)
        self.max_forward = float(self.get_parameter("max_forward").value)
        self.target_distance = float(self.get_parameter("target_distance").value)
        self.distance_tolerance = float(self.get_parameter("distance_tolerance").value)
        self.diff_tolerance = float(self.get_parameter("diff_tolerance").value)
        self.stable_time_sec = float(self.get_parameter("stable_time_sec").value)
        self.sensor_timeout_sec = float(self.get_parameter("sensor_timeout_sec").value)
        rate_hz = float(self.get_parameter("control_rate_hz").value)

        self.enabled = False
        self.left_range = None
        self.right_range = None
        self.left_max_range = 1.5
        self.right_max_range = 1.5
        self.left_stamp = 0.0
        self.right_stamp = 0.0
        self.stable_start = None
        self.done_sent = False

        self.cmd_pub = self.create_publisher(Twist, Ifc.TOPIC_CMD_VEL, 10)
        self.done_pub = self.create_publisher(Empty, Ifc.TOPIC_ALIGN_DONE, 10)
        self.event_pub = self.create_publisher(String, Ifc.TOPIC_TASK_EVENT, 10)

        self.create_subscription(Bool, Ifc.TOPIC_ALIGN_ENABLE, self.on_enable, 10)
        self.create_subscription(Range, Ifc.TOPIC_ALIGN_LEFT, self.on_left, 10)
        self.create_subscription(Range, Ifc.TOPIC_ALIGN_RIGHT, self.on_right, 10)

        period = 1.0 / max(rate_hz, 1.0)
        self.timer = self.create_timer(period, self.on_tick)
        self.get_logger().info("AlignController ready.")

    def on_enable(self, msg: Bool):
        enable = bool(msg.data)
        if enable == self.enabled:
            return
        self.enabled = enable
        self.stable_start = None
        self.done_sent = False
        if not self.enabled:
            self.stop_motion()
            self.publish_event("align_controller disabled")
        else:
            self.publish_event("align_controller enabled")

    def on_left(self, msg: Range):
        self.left_max_range = float(msg.max_range) if msg.max_range > 0.0 else self.left_max_range
        r = float(msg.range)
        # If no return is detected, Range may be +inf. Use max_range so controller
        # can still approach the target instead of stalling.
        if (not math.isfinite(r)) or r <= 0.0 or r > self.left_max_range:
            r = self.left_max_range
        self.left_range = r
        self.left_stamp = time.monotonic()

    def on_right(self, msg: Range):
        self.right_max_range = float(msg.max_range) if msg.max_range > 0.0 else self.right_max_range
        r = float(msg.range)
        if (not math.isfinite(r)) or r <= 0.0 or r > self.right_max_range:
            r = self.right_max_range
        self.right_range = r
        self.right_stamp = time.monotonic()

    def stop_motion(self):
        self.cmd_pub.publish(Twist())

    def publish_event(self, text: str):
        self.event_pub.publish(String(data=text))

    @staticmethod
    def _is_valid_range(value: float) -> bool:
        return value is not None and math.isfinite(value) and value > 0.0

    @staticmethod
    def _clamp(v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def on_tick(self):
        if not self.enabled:
            return

        now = time.monotonic()
        if (now - self.left_stamp) > self.sensor_timeout_sec or (now - self.right_stamp) > self.sensor_timeout_sec:
            self.stop_motion()
            self.stable_start = None
            return

        if not self._is_valid_range(self.left_range) or not self._is_valid_range(self.right_range):
            self.stop_motion()
            self.stable_start = None
            return

        diff = self.left_range - self.right_range
        mean_dist = 0.5 * (self.left_range + self.right_range)
        dist_err = mean_dist - self.target_distance

        # For diff = left - right:
        # diff > 0 should command a left turn (positive yaw) to re-center.
        yaw_cmd = self._clamp(self.yaw_sign * (self.kp_yaw * diff), -self.max_yaw, self.max_yaw)
        # Positive dist_err means "too far from target", so we should move forward.
        fwd_cmd = self._clamp(self.kp_forward * dist_err, -self.max_forward, self.max_forward)

        aligned = abs(diff) < self.diff_tolerance and abs(dist_err) < self.distance_tolerance
        if aligned:
            if self.stable_start is None:
                self.stable_start = now
            elif (now - self.stable_start) >= self.stable_time_sec and not self.done_sent:
                self.stop_motion()
                self.done_pub.publish(Empty())
                self.publish_event("align_controller: alignment done")
                self.done_sent = True
                self.enabled = False
                return
        else:
            self.stable_start = None

        cmd = Twist()
        cmd.linear.x = fwd_cmd
        cmd.angular.z = yaw_cmd
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = AlignController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_motion()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
