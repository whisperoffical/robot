#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from malt_interfaces import MaltInterfaces as Ifc


class FilterSystemMock(Node):
    """
    Mock of the brewery filter-tank control system.

    Provides simple ROS 2 Trigger services that your task logic can call:
      - /open_hatch
      - /close_hatch
      - /start_discharge
      - /stop_discharge

    And publishes a human-readable state on:
      - /filter_system/state
    """

    def __init__(self):
        super().__init__("filter_system_mock")
        self._state_pub = self.create_publisher(String, Ifc.TOPIC_FILTER_STATE, 10)
        self._discharge_active_pub = self.create_publisher(Bool, Ifc.TOPIC_DISCHARGE_ACTIVE, 10)
        self._discharge_rate_pub = self.create_publisher(Float32, Ifc.TOPIC_DISCHARGE_RATE, 10)
        self._discharge_progress_pub = self.create_publisher(Float32, Ifc.TOPIC_DISCHARGE_PROGRESS, 10)
        self._discharge_complete_pub = self.create_publisher(Bool, Ifc.TOPIC_DISCHARGE_COMPLETE, 10)

        self._hatch_open = False
        self._discharging = False
        self._discharge_completed = False
        self._discharge_start_t = 0.0

        def declare_if_missing(name, default_value):
            if not self.has_parameter(name):
                self.declare_parameter(name, default_value)

        declare_if_missing("mock_discharge_duration_sec", 20.0)
        declare_if_missing("mock_total_mass_kg", 30.0)
        self.mock_discharge_duration_sec = float(self.get_parameter("mock_discharge_duration_sec").value)
        self.mock_total_mass_kg = float(self.get_parameter("mock_total_mass_kg").value)
        duration = max(self.mock_discharge_duration_sec, 0.1)
        self._mock_rate_kgps = self.mock_total_mass_kg / duration

        self.create_service(Trigger, Ifc.SRV_OPEN_HATCH, self.open_hatch)
        self.create_service(Trigger, Ifc.SRV_CLOSE_HATCH, self.close_hatch)
        self.create_service(Trigger, Ifc.SRV_START_DISCHARGE, self.start_discharge)
        self.create_service(Trigger, Ifc.SRV_STOP_DISCHARGE, self.stop_discharge)

        self._timer = self.create_timer(0.2, self.publish_state)
        self.get_logger().info("FilterSystemMock ready: /open_hatch /close_hatch /start_discharge /stop_discharge")

    def publish_state(self):
        progress = 0.0
        if self._discharging and self._discharge_start_t > 0.0:
            elapsed = time.monotonic() - self._discharge_start_t
            duration = max(self.mock_discharge_duration_sec, 0.1)
            progress = max(0.0, min(1.0, elapsed / duration))
            if progress >= 1.0:
                self._discharging = False
                self._discharge_completed = True

        parts = [
            "HATCH_OPEN" if self._hatch_open else "HATCH_CLOSED",
            "DISCHARGING" if self._discharging else "IDLE",
            f"PROGRESS={progress:.2f}",
        ]
        self._state_pub.publish(String(data="|".join(parts)))
        self._discharge_active_pub.publish(Bool(data=self._discharging))
        self._discharge_rate_pub.publish(Float32(data=self._mock_rate_kgps if self._discharging else 0.0))
        self._discharge_progress_pub.publish(Float32(data=progress))
        self._discharge_complete_pub.publish(Bool(data=self._discharge_completed))

    def open_hatch(self, request, response):
        if self._hatch_open:
            response.success = True
            response.message = "already open"
            return response
        self._hatch_open = True
        response.success = True
        response.message = "opened"
        return response

    def close_hatch(self, request, response):
        if self._discharging:
            response.success = False
            response.message = "cannot close while discharging"
            return response
        self._hatch_open = False
        response.success = True
        response.message = "closed"
        return response

    def start_discharge(self, request, response):
        if not self._hatch_open:
            response.success = False
            response.message = "hatch closed; open first"
            return response
        if self._discharging:
            response.success = True
            response.message = "already discharging"
            return response
        self._discharging = True
        self._discharge_completed = False
        self._discharge_start_t = time.monotonic()
        response.success = True
        response.message = "discharge started"
        return response

    def stop_discharge(self, request, response):
        if not self._discharging:
            response.success = True
            response.message = "already stopped"
            return response
        self._discharging = False
        self._discharge_completed = True
        response.success = True
        response.message = "discharge stopped"
        return response


def main():
    rclpy.init()
    node = FilterSystemMock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
