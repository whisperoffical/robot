#!/usr/bin/env python3

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from malt_interfaces import MaltInterfaces as Ifc


class HopperLoadSimulator(Node):
    """
    Lightweight hopper mass simulator driven by discharge flow and base motion.

    This node lets us validate leveling logic without particle simulation:
    - subscribes to discharge flow and cmd_vel
    - integrates hopper mass
    - synthesizes left/right and front/rear load split
    - publishes virtual pile signals (peak_x, peak_h, fill_ratio)
    """

    def __init__(self):
        super().__init__("hopper_load_simulator")

        def declare_if_missing(name, default_value):
            if not self.has_parameter(name):
                self.declare_parameter(name, default_value)

        declare_if_missing("use_sim_time", True)
        declare_if_missing("publish_rate_hz", 20.0)
        declare_if_missing("hopper_capacity_kg", 35.0)
        declare_if_missing("auto_reset_on_discharge_start", True)
        declare_if_missing("lateral_bias_gain", 0.9)
        declare_if_missing("forward_bias_gain", 1.3)
        declare_if_missing("peak_height_at_full_m", 0.25)
        declare_if_missing("publish_virtual_vision", True)

        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.hopper_capacity_kg = float(self.get_parameter("hopper_capacity_kg").value)
        self.auto_reset_on_discharge_start = bool(self.get_parameter("auto_reset_on_discharge_start").value)
        self.lateral_bias_gain = float(self.get_parameter("lateral_bias_gain").value)
        self.forward_bias_gain = float(self.get_parameter("forward_bias_gain").value)
        self.peak_height_at_full_m = float(self.get_parameter("peak_height_at_full_m").value)
        self.publish_virtual_vision = bool(self.get_parameter("publish_virtual_vision").value)

        self.discharge_active = False
        self.discharge_rate_kgps = 0.0
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.left_mass = 0.0
        self.right_mass = 0.0
        self.front_mass = 0.0
        self.rear_mass = 0.0
        self._last_tick = time.monotonic()
        self._last_discharge_active = False

        self.event_pub = self.create_publisher(String, Ifc.TOPIC_TASK_EVENT, 10)
        self.mass_total_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_TOTAL_MASS, 10)
        self.mass_left_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_LEFT_MASS, 10)
        self.mass_right_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_RIGHT_MASS, 10)
        self.mass_front_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_FRONT_MASS, 10)
        self.mass_rear_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_REAR_MASS, 10)
        self.peak_x_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_PEAK_X, 10)
        self.peak_h_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_PEAK_H, 10)
        self.fill_ratio_pub = self.create_publisher(Float32, Ifc.TOPIC_HOPPER_FILL_RATIO, 10)

        self.create_subscription(Bool, Ifc.TOPIC_DISCHARGE_ACTIVE, self.on_discharge_active, 10)
        self.create_subscription(Float32, Ifc.TOPIC_DISCHARGE_RATE, self.on_discharge_rate, 10)
        self.create_subscription(Twist, Ifc.TOPIC_CMD_VEL, self.on_cmd_vel, 10)

        period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.timer = self.create_timer(period, self.on_tick)
        self.get_logger().info("HopperLoadSimulator ready.")

    def publish_event(self, text: str):
        self.event_pub.publish(String(data=text))

    def on_discharge_active(self, msg: Bool):
        self.discharge_active = bool(msg.data)

    def on_discharge_rate(self, msg: Float32):
        self.discharge_rate_kgps = max(0.0, float(msg.data))

    def on_cmd_vel(self, msg: Twist):
        self.last_cmd_v = float(msg.linear.x)
        self.last_cmd_w = float(msg.angular.z)

    @staticmethod
    def _clamp(v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def _total_mass(self) -> float:
        return max(0.0, self.left_mass + self.right_mass)

    def _reset_mass(self):
        self.left_mass = 0.0
        self.right_mass = 0.0
        self.front_mass = 0.0
        self.rear_mass = 0.0

    def on_tick(self):
        now = time.monotonic()
        dt = max(0.0, now - self._last_tick)
        self._last_tick = now

        if self.auto_reset_on_discharge_start and (not self._last_discharge_active) and self.discharge_active:
            self._reset_mass()
            self.publish_event("hopper_load_simulator: reset load on discharge start")
        self._last_discharge_active = self.discharge_active

        if self.discharge_active and self.discharge_rate_kgps > 0.0 and dt > 0.0:
            add_mass = self.discharge_rate_kgps * dt
            lateral_bias = self._clamp(self.lateral_bias_gain * self.last_cmd_w, -0.8, 0.8)
            forward_bias = self._clamp(self.forward_bias_gain * self.last_cmd_v, -0.8, 0.8)

            left_frac = 0.5 - 0.5 * lateral_bias
            right_frac = 1.0 - left_frac
            front_frac = 0.5 + 0.5 * forward_bias
            rear_frac = 1.0 - front_frac

            self.left_mass += add_mass * left_frac
            self.right_mass += add_mass * right_frac
            self.front_mass += add_mass * front_frac
            self.rear_mass += add_mass * rear_frac

        total = self._total_mass()
        cap = max(self.hopper_capacity_kg, 1e-6)
        fill_ratio = self._clamp(total / cap, 0.0, 1.2)
        lr_norm = (self.right_mass - self.left_mass) / max(total, 1e-6)
        peak_x = self._clamp(lr_norm, -1.0, 1.0)
        peak_h = self.peak_height_at_full_m * fill_ratio * (1.0 + 0.7 * abs(peak_x))

        self.mass_total_pub.publish(Float32(data=total))
        self.mass_left_pub.publish(Float32(data=self.left_mass))
        self.mass_right_pub.publish(Float32(data=self.right_mass))
        self.mass_front_pub.publish(Float32(data=self.front_mass))
        self.mass_rear_pub.publish(Float32(data=self.rear_mass))

        if self.publish_virtual_vision:
            self.peak_x_pub.publish(Float32(data=peak_x))
            self.peak_h_pub.publish(Float32(data=peak_h))
            self.fill_ratio_pub.publish(Float32(data=self._clamp(fill_ratio, 0.0, 1.0)))


def main():
    rclpy.init()
    node = HopperLoadSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
