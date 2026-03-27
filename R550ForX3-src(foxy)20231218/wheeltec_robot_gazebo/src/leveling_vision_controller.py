#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from malt_interfaces import MaltInterfaces as Ifc


class LevelingVisionController(Node):
    """
    Vision-guided leveling controller.

    Inputs:
    - /malt_leveling_enable (Bool): enable/disable leveling controller
    - /hopper/peak_x (Float32): normalized lateral pile offset in hopper frame
      left = negative, right = positive, center ~ 0
    - /hopper/peak_h (Float32): pile peak height (meters)
    - /hopper/fill_ratio (Float32): normalized fill [0, 1]

    Output:
    - /cmd_vel (Twist)
    """

    def __init__(self):
        super().__init__("leveling_vision_controller")

        def declare_if_missing(name, default_value):
            if not self.has_parameter(name):
                self.declare_parameter(name, default_value)

        declare_if_missing("use_sim_time", True)
        declare_if_missing("control_rate_hz", 15.0)
        declare_if_missing("sensor_timeout_sec", 0.8)
        declare_if_missing("kp_yaw", 0.9)
        declare_if_missing("max_yaw", 0.45)
        declare_if_missing("base_forward_speed", 0.03)
        declare_if_missing("peak_height_limit", 0.22)
        declare_if_missing("fill_ratio_slowdown_start", 0.70)
        declare_if_missing("fill_ratio_stop", 0.96)

        self.control_rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.sensor_timeout_sec = float(self.get_parameter("sensor_timeout_sec").value)
        self.kp_yaw = float(self.get_parameter("kp_yaw").value)
        self.max_yaw = float(self.get_parameter("max_yaw").value)
        self.base_forward_speed = float(self.get_parameter("base_forward_speed").value)
        self.peak_height_limit = float(self.get_parameter("peak_height_limit").value)
        self.fill_ratio_slowdown_start = float(self.get_parameter("fill_ratio_slowdown_start").value)
        self.fill_ratio_stop = float(self.get_parameter("fill_ratio_stop").value)

        self.enabled = False
        self.peak_x = None
        self.peak_h = None
        self.fill_ratio = None
        self.peak_x_stamp = 0.0
        self.peak_h_stamp = 0.0
        self.fill_ratio_stamp = 0.0

        self.cmd_pub = self.create_publisher(Twist, Ifc.TOPIC_CMD_VEL, 10)
        self.event_pub = self.create_publisher(String, Ifc.TOPIC_TASK_EVENT, 10)

        self.create_subscription(Bool, Ifc.TOPIC_LEVELING_ENABLE, self.on_enable, 10)
        self.create_subscription(Float32, Ifc.TOPIC_HOPPER_PEAK_X, self.on_peak_x, 10)
        self.create_subscription(Float32, Ifc.TOPIC_HOPPER_PEAK_H, self.on_peak_h, 10)
        self.create_subscription(Float32, Ifc.TOPIC_HOPPER_FILL_RATIO, self.on_fill_ratio, 10)

        period = 1.0 / max(self.control_rate_hz, 1.0)
        self.timer = self.create_timer(period, self.on_tick)
        self.get_logger().info("LevelingVisionController ready.")

    def on_enable(self, msg: Bool):
        new_enabled = bool(msg.data)
        if new_enabled == self.enabled:
            return
        self.enabled = new_enabled
        if not self.enabled:
            self.stop_motion()
            self.publish_event("leveling_vision_controller disabled")
        else:
            self.publish_event("leveling_vision_controller enabled")

    def on_peak_x(self, msg: Float32):
        self.peak_x = float(msg.data)
        self.peak_x_stamp = time.monotonic()

    def on_peak_h(self, msg: Float32):
        self.peak_h = float(msg.data)
        self.peak_h_stamp = time.monotonic()

    def on_fill_ratio(self, msg: Float32):
        self.fill_ratio = float(msg.data)
        self.fill_ratio_stamp = time.monotonic()

    def publish_event(self, text: str):
        self.event_pub.publish(String(data=text))

    def stop_motion(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def _clamp(v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def _fresh(self, stamp: float) -> bool:
        return stamp > 0.0 and (time.monotonic() - stamp) <= self.sensor_timeout_sec

    def _forward_gain_from_fill(self) -> float:
        # Reduce fore-aft activity when hopper is close to full.
        if self.fill_ratio is None or not math.isfinite(self.fill_ratio):
            return 1.0
        if self.fill_ratio >= self.fill_ratio_stop:
            return 0.0
        if self.fill_ratio <= self.fill_ratio_slowdown_start:
            return 1.0
        span = max(self.fill_ratio_stop - self.fill_ratio_slowdown_start, 1e-6)
        return self._clamp((self.fill_ratio_stop - self.fill_ratio) / span, 0.0, 1.0)

    def on_tick(self):
        if not self.enabled:
            return

        if not self._fresh(self.peak_x_stamp):
            # Vision signal lost: safest action is hold.
            self.stop_motion()
            return

        peak_x = self.peak_x if (self.peak_x is not None and math.isfinite(self.peak_x)) else 0.0
        peak_h = self.peak_h if (self.peak_h is not None and math.isfinite(self.peak_h)) else 0.0

        cmd = Twist()
        cmd.angular.z = self._clamp(self.kp_yaw * peak_x, -self.max_yaw, self.max_yaw)

        gain = self._forward_gain_from_fill()
        if peak_h >= self.peak_height_limit:
            # If the pile peak grows too high, hold x and only trim yaw.
            cmd.linear.x = 0.0
        else:
            cmd.linear.x = gain * self.base_forward_speed

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = LevelingVisionController()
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
