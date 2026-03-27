#!/usr/bin/env python3

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from sensor_msgs.msg import Range, Temperature
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from malt_interfaces import MaltInterfaces as Ifc


class MaltTaskStateMachine(Node):
    """
    Task state machine V0 for brewery spent-grain receiving workflow.

    Scope:
    - The filter tank performs its own scraper / automatic discharge.
    - The robot does not enter the tank to scrape grain.
    - The robot acts as a mobile receiving platform:
      1) navigate to the discharge outlet,
      2) align the receiving hopper / bagged bin to the outlet,
      3) handshake with the filter system,
      4) open the outlet and start automatic discharge,
      5) redistribute the falling grain inside the receiving bin,
      6) stop discharge and close the outlet,
      7) move to cooling, packaging, and recovery stages.
    - Keeps the same ROS interfaces for simulation and real robot.
    - Uses Trigger service contracts for filter-tank handshakes.
    """

    def __init__(self):
        super().__init__("malt_task_state_machine")

        # In ROS 2, launch files may inject parameters (notably `use_sim_time`)
        # before user code runs. Guard declarations to avoid duplicate-declare
        # crashes when overrides are present.
        def declare_if_missing(name, default_value):
            if not self.has_parameter(name):
                self.declare_parameter(name, default_value)

        declare_if_missing("use_sim_time", True)
        declare_if_missing("use_mock", True)
        declare_if_missing("auto_start", False)
        declare_if_missing("use_nav2_for_nav_to_port", True)
        declare_if_missing("nav2_server_wait_sec", 30.0)
        declare_if_missing("nav2_timeout_sec", 120.0)
        declare_if_missing("nav2_reject_fallback", False)
        declare_if_missing("nav2_fail_fallback", False)
        declare_if_missing("nav2_unavailable_fallback", False)
        declare_if_missing("nav_waypoint_enabled", True)
        declare_if_missing("nav_waypoint_frame", "odom_combined")
        declare_if_missing("nav_waypoint_x", 3.10)
        declare_if_missing("nav_waypoint_y", -1.10)
        declare_if_missing("nav_waypoint_yaw", 0.0)
        declare_if_missing("nav_waypoint2_enabled", True)
        declare_if_missing("nav_waypoint2_frame", "odom_combined")
        declare_if_missing("nav_waypoint2_x", 3.80)
        declare_if_missing("nav_waypoint2_y", -1.10)
        declare_if_missing("nav_waypoint2_yaw", 1.5708)
        # Direct pre-docking pose. We now treat NAV_TO_PORT as a single pose
        # approach, then hand off to ALIGNING for the last centimeter-level trim.
        # In the default Gazebo task flow, odom_combined is the most stable frame
        # because we are not bringing up SLAM/Nav2.
        declare_if_missing("nav_goal_frame", "odom_combined")
        # Fixed docking pose for the brewery cell:
        # approach from negative Y, keep the body parallel to world Y, and place
        # the front hopper under the outlet by geometry rather than by range.
        declare_if_missing("nav_goal_x", 3.80)
        declare_if_missing("nav_goal_y", 0.0)
        declare_if_missing("nav_goal_yaw", 1.5708)
        declare_if_missing("use_prealign", True)
        declare_if_missing("use_tf_nav_to_port", True)
        declare_if_missing("tf_nav_base_frame", "base_footprint")
        declare_if_missing("tf_nav_target_frame", "discharge_port_frame")
        declare_if_missing("tf_nav_stop_distance", 1.25)
        declare_if_missing("tf_nav_linear_k", 0.35)
        declare_if_missing("tf_nav_angular_k", 0.8)
        # Diff-drive yaw sign can differ by wheel-axis convention in URDF/Gazebo.
        declare_if_missing("tf_nav_yaw_sign", 1.0)
        declare_if_missing("tf_nav_max_linear", 0.22)
        declare_if_missing("tf_nav_max_angular", 0.5)
        declare_if_missing("tf_nav_arrive_dy_tolerance", 0.5)
        declare_if_missing("tf_nav_heading_limit", 0.2)
        declare_if_missing("tf_nav_near_heading_limit", 0.35)
        declare_if_missing("tf_nav_stage1_heading_limit", 0.9)
        declare_if_missing("tf_nav_stage2_heading_limit", 0.22)
        declare_if_missing("tf_nav_stage1_min_linear", 0.06)
        declare_if_missing("tf_nav_stage2_min_linear", 0.03)
        declare_if_missing("tf_nav_stage_position_tolerance", 0.18)
        declare_if_missing("tf_nav_stage_yaw_tolerance", 0.35)
        declare_if_missing("tf_nav_stage1_x", -2.3)
        declare_if_missing("tf_nav_stage1_y", -1.15)
        declare_if_missing("tf_nav_stage1_yaw", -1.2)
        declare_if_missing("tf_nav_stage2_x", -1.0)
        declare_if_missing("tf_nav_stage2_y", -1.45)
        declare_if_missing("tf_nav_stage2_yaw", 0.0)
        declare_if_missing("tf_nav_stage3_x", 1.15)
        declare_if_missing("tf_nav_stage3_y", -1.45)
        declare_if_missing("tf_nav_stage3_yaw", 0.0)
        declare_if_missing("tf_nav_stage4_x", 0.35)
        declare_if_missing("tf_nav_stage4_y", 0.0)
        declare_if_missing("tf_nav_stage4_yaw", 3.14159)
        declare_if_missing("prealign_timeout_sec", 75.0)
        declare_if_missing("prealign_target_distance", 0.70)
        declare_if_missing("prealign_forward_speed", 0.18)
        # Default to straight coarse approach; enable yaw correction after needed.
        declare_if_missing("prealign_yaw_gain", 0.0)
        declare_if_missing("prealign_max_yaw", 0.5)
        declare_if_missing("prealign_auto_reverse", True)
        declare_if_missing("prealign_reverse_check_sec", 3.0)
        declare_if_missing("align_wait_sec", 2.0)
        declare_if_missing("use_align_controller", False)
        declare_if_missing("align_timeout_sec", 60.0)
        declare_if_missing("service_timeout_sec", 3.0)
        declare_if_missing("level_duration_sec", 20.0)
        declare_if_missing("level_switch_period_sec", 2.0)
        declare_if_missing("use_vision_leveling", False)
        # During discharge we want grain to fall into the receiving hopper as
        # evenly as possible. Use a small fore-aft dithering motion (no heading
        # swing) to avoid large body oscillations near the fixed docking pose.
        declare_if_missing("level_forward_speed", 0.05)
        declare_if_missing("level_yaw_rate", 0.0)
        # Backward-compat parameter kept for older configs; not used for diff-drive.
        declare_if_missing("level_lateral_speed", 0.08)
        declare_if_missing("cooling_threshold_c", 35.0)
        declare_if_missing("mock_cooling_wait_sec", 20.0)
        declare_if_missing("package_wait_sec", 3.0)
        declare_if_missing("recycle_wait_sec", 2.0)
        declare_if_missing("heartbeat_period_sec", 5.0)

        self.use_mock = bool(self.get_parameter("use_mock").value)
        self.use_nav2_for_nav_to_port = bool(self.get_parameter("use_nav2_for_nav_to_port").value)
        self.nav2_server_wait_sec = float(self.get_parameter("nav2_server_wait_sec").value)
        self.nav2_timeout_sec = float(self.get_parameter("nav2_timeout_sec").value)
        self.nav2_reject_fallback = bool(self.get_parameter("nav2_reject_fallback").value)
        self.nav2_fail_fallback = bool(self.get_parameter("nav2_fail_fallback").value)
        self.nav2_unavailable_fallback = bool(self.get_parameter("nav2_unavailable_fallback").value)
        self.nav_waypoint_enabled = bool(self.get_parameter("nav_waypoint_enabled").value)
        self.nav_waypoint_frame = str(self.get_parameter("nav_waypoint_frame").value)
        self.nav_waypoint_x = float(self.get_parameter("nav_waypoint_x").value)
        self.nav_waypoint_y = float(self.get_parameter("nav_waypoint_y").value)
        self.nav_waypoint_yaw = float(self.get_parameter("nav_waypoint_yaw").value)
        self.nav_waypoint2_enabled = bool(self.get_parameter("nav_waypoint2_enabled").value)
        self.nav_waypoint2_frame = str(self.get_parameter("nav_waypoint2_frame").value)
        self.nav_waypoint2_x = float(self.get_parameter("nav_waypoint2_x").value)
        self.nav_waypoint2_y = float(self.get_parameter("nav_waypoint2_y").value)
        self.nav_waypoint2_yaw = float(self.get_parameter("nav_waypoint2_yaw").value)
        self.nav_goal_frame = str(self.get_parameter("nav_goal_frame").value)
        self.nav_goal_x = float(self.get_parameter("nav_goal_x").value)
        self.nav_goal_y = float(self.get_parameter("nav_goal_y").value)
        self.nav_goal_yaw = float(self.get_parameter("nav_goal_yaw").value)
        self.use_prealign = bool(self.get_parameter("use_prealign").value)
        self.use_tf_nav_to_port = bool(self.get_parameter("use_tf_nav_to_port").value)
        self.tf_nav_base_frame = str(self.get_parameter("tf_nav_base_frame").value)
        self.tf_nav_target_frame = str(self.get_parameter("tf_nav_target_frame").value)
        self.tf_nav_stop_distance = float(self.get_parameter("tf_nav_stop_distance").value)
        self.tf_nav_linear_k = float(self.get_parameter("tf_nav_linear_k").value)
        self.tf_nav_angular_k = float(self.get_parameter("tf_nav_angular_k").value)
        self.tf_nav_yaw_sign = float(self.get_parameter("tf_nav_yaw_sign").value)
        self.tf_nav_max_linear = float(self.get_parameter("tf_nav_max_linear").value)
        self.tf_nav_max_angular = float(self.get_parameter("tf_nav_max_angular").value)
        self.tf_nav_arrive_dy_tolerance = float(self.get_parameter("tf_nav_arrive_dy_tolerance").value)
        self.tf_nav_heading_limit = float(self.get_parameter("tf_nav_heading_limit").value)
        self.tf_nav_near_heading_limit = float(self.get_parameter("tf_nav_near_heading_limit").value)
        self.tf_nav_stage1_heading_limit = float(self.get_parameter("tf_nav_stage1_heading_limit").value)
        self.tf_nav_stage2_heading_limit = float(self.get_parameter("tf_nav_stage2_heading_limit").value)
        self.tf_nav_stage1_min_linear = float(self.get_parameter("tf_nav_stage1_min_linear").value)
        self.tf_nav_stage2_min_linear = float(self.get_parameter("tf_nav_stage2_min_linear").value)
        self.tf_nav_stage_position_tolerance = float(self.get_parameter("tf_nav_stage_position_tolerance").value)
        self.tf_nav_stage_yaw_tolerance = float(self.get_parameter("tf_nav_stage_yaw_tolerance").value)
        self.tf_nav_stage1_x = float(self.get_parameter("tf_nav_stage1_x").value)
        self.tf_nav_stage1_y = float(self.get_parameter("tf_nav_stage1_y").value)
        self.tf_nav_stage1_yaw = float(self.get_parameter("tf_nav_stage1_yaw").value)
        self.tf_nav_stage2_x = float(self.get_parameter("tf_nav_stage2_x").value)
        self.tf_nav_stage2_y = float(self.get_parameter("tf_nav_stage2_y").value)
        self.tf_nav_stage2_yaw = float(self.get_parameter("tf_nav_stage2_yaw").value)
        self.tf_nav_stage3_x = float(self.get_parameter("tf_nav_stage3_x").value)
        self.tf_nav_stage3_y = float(self.get_parameter("tf_nav_stage3_y").value)
        self.tf_nav_stage3_yaw = float(self.get_parameter("tf_nav_stage3_yaw").value)
        self.tf_nav_stage4_x = float(self.get_parameter("tf_nav_stage4_x").value)
        self.tf_nav_stage4_y = float(self.get_parameter("tf_nav_stage4_y").value)
        self.tf_nav_stage4_yaw = float(self.get_parameter("tf_nav_stage4_yaw").value)
        self.prealign_timeout_sec = float(self.get_parameter("prealign_timeout_sec").value)
        self.prealign_target_distance = float(self.get_parameter("prealign_target_distance").value)
        self.prealign_forward_speed = float(self.get_parameter("prealign_forward_speed").value)
        self.prealign_yaw_gain = float(self.get_parameter("prealign_yaw_gain").value)
        self.prealign_max_yaw = float(self.get_parameter("prealign_max_yaw").value)
        self.prealign_auto_reverse = bool(self.get_parameter("prealign_auto_reverse").value)
        self.prealign_reverse_check_sec = float(self.get_parameter("prealign_reverse_check_sec").value)
        self.use_align_controller = bool(self.get_parameter("use_align_controller").value)
        self.align_wait_sec = float(self.get_parameter("align_wait_sec").value)
        self.align_timeout_sec = float(self.get_parameter("align_timeout_sec").value)
        self.service_timeout_sec = float(self.get_parameter("service_timeout_sec").value)
        self.level_duration_sec = float(self.get_parameter("level_duration_sec").value)
        self.level_switch_period_sec = float(self.get_parameter("level_switch_period_sec").value)
        self.use_vision_leveling = bool(self.get_parameter("use_vision_leveling").value)
        self.level_forward_speed = float(self.get_parameter("level_forward_speed").value)
        self.level_yaw_rate = float(self.get_parameter("level_yaw_rate").value)
        self.level_lateral_speed = float(self.get_parameter("level_lateral_speed").value)
        self.cooling_threshold_c = float(self.get_parameter("cooling_threshold_c").value)
        self.mock_cooling_wait_sec = float(self.get_parameter("mock_cooling_wait_sec").value)
        self.package_wait_sec = float(self.get_parameter("package_wait_sec").value)
        self.recycle_wait_sec = float(self.get_parameter("recycle_wait_sec").value)
        self.heartbeat_period_sec = float(self.get_parameter("heartbeat_period_sec").value)

        start_topic_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.state_pub = self.create_publisher(String, Ifc.TOPIC_TASK_STATE, 10)
        self.event_pub = self.create_publisher(String, Ifc.TOPIC_TASK_EVENT, 10)
        self.align_enable_pub = self.create_publisher(Bool, Ifc.TOPIC_ALIGN_ENABLE, 10)
        self.leveling_enable_pub = self.create_publisher(Bool, Ifc.TOPIC_LEVELING_ENABLE, 10)
        self.cmd_pub = self.create_publisher(Twist, Ifc.TOPIC_CMD_VEL, 10)

        self.create_subscription(String, Ifc.TOPIC_TASK_START, self.on_start, start_topic_qos)
        self.create_subscription(Empty, Ifc.TOPIC_TASK_ABORT, self.on_abort, 10)
        self.create_subscription(Empty, Ifc.TOPIC_ALIGN_DONE, self.on_align_done, 10)
        self.create_subscription(Range, Ifc.TOPIC_ALIGN_LEFT, self.on_align_left, 10)
        self.create_subscription(Range, Ifc.TOPIC_ALIGN_RIGHT, self.on_align_right, 10)
        self.create_subscription(Temperature, Ifc.TOPIC_TEMPERATURE, self.on_temperature, 10)

        self.open_hatch_cli = self.create_client(Trigger, Ifc.SRV_OPEN_HATCH)
        self.close_hatch_cli = self.create_client(Trigger, Ifc.SRV_CLOSE_HATCH)
        self.start_discharge_cli = self.create_client(Trigger, Ifc.SRV_START_DISCHARGE)
        self.stop_discharge_cli = self.create_client(Trigger, Ifc.SRV_STOP_DISCHARGE)
        self.nav2_ac = ActionClient(self, NavigateToPose, Ifc.ACTION_NAV_TO_POSE)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = "IDLE"
        self.task_active = False
        self.abort_requested = False
        self.state_enter_time = time.time()
        self.last_temperature_c = None
        self.discharge_started = False
        self.align_done = False
        self.align_left = None
        self.align_right = None
        self.align_left_max = 1.5
        self.align_right_max = 1.5
        self.align_left_stamp = 0.0
        self.align_right_stamp = 0.0
        self._pending_call = None  # (name, future, deadline_monotonic)
        self._nav_goal_future = None
        self._nav_result_future = None
        self._nav_started = False
        self._nav_fallback = False
        self._last_nav_debug_time = 0.0
        self._nav_stage_index = 0
        self._tf_stage_index = 0
        self._force_tf_final_stage = False
        self._prealign_dir_sign = 1.0
        self._prealign_check_t0 = 0.0
        self._prealign_check_mean0 = None
        self._prealign_reversed_once = False
        self._tf_prev_abs_heading_err = None
        self._tf_worse_count = 0
        self._tf_stage_pos_locked = False
        self._last_heartbeat_time = 0.0
        self._start_count = 0

        self.timer = self.create_timer(0.2, self.on_tick)
        self.publish_state("IDLE")
        self.publish_align_enable(False)
        self.publish_leveling_enable(False)
        self.publish_event("READY: waiting for /malt_task_start")

        if bool(self.get_parameter("auto_start").value):
            self.task_active = True
            self.transition("NAV_TO_PORT", "auto_start enabled")

        self.get_logger().info("MaltTaskStateMachine ready.")

    def publish_state(self, state_text: str):
        self.state_pub.publish(String(data=state_text))

    def publish_event(self, event_text: str, log: bool = True):
        self.event_pub.publish(String(data=event_text))
        if log:
            self.get_logger().info(event_text)

    def publish_heartbeat(self, force: bool = False):
        if self.heartbeat_period_sec <= 0.0:
            return
        now = time.monotonic()
        if (not force) and (now - self._last_heartbeat_time) < self.heartbeat_period_sec:
            return
        self._last_heartbeat_time = now
        pending_name = self._pending_call[0] if self._pending_call is not None else "none"
        self.publish_event(
            "HEARTBEAT: "
            f"state={self.state} active={self.task_active} abort={self.abort_requested} "
            f"pending={pending_name} starts={self._start_count}",
            log=False,
        )

    def transition(self, new_state: str, reason: str):
        self.state = new_state
        self.state_enter_time = time.time()
        self.publish_state(new_state)
        self.publish_align_enable(new_state == "ALIGNING")
        self.publish_leveling_enable(self.use_vision_leveling and new_state == "LEVELING")
        self.publish_event(f"STATE {new_state}: {reason}")

    def on_start(self, msg: String):
        self._start_count += 1
        if self.task_active and self.state not in ("DONE", "FAULT", "ABORTED"):
            self.publish_event(f"start ignored: task already active (count={self._start_count})")
            return
        self.abort_requested = False
        self.task_active = True
        self.discharge_started = False
        self.align_done = False
        self._nav_goal_future = None
        self._nav_result_future = None
        self._nav_started = False
        self._nav_fallback = False
        self._nav_stage_index = 0
        self._tf_stage_index = 0
        self._force_tf_final_stage = False
        self._prealign_dir_sign = 1.0
        self._prealign_check_t0 = 0.0
        self._prealign_check_mean0 = None
        self._prealign_reversed_once = False
        self._tf_prev_abs_heading_err = None
        self._tf_worse_count = 0
        self._tf_stage_pos_locked = False
        self.publish_event(f"task start command[{self._start_count}]: {msg.data}")
        self.transition("NAV_TO_PORT", "start requested")

    def on_abort(self, _msg: Empty):
        self.abort_requested = True
        self.publish_event("abort requested")

    def on_temperature(self, msg: Temperature):
        self.last_temperature_c = float(msg.temperature)

    def on_align_left(self, msg: Range):
        self.align_left_max = float(msg.max_range) if msg.max_range > 0.0 else self.align_left_max
        r = float(msg.range)
        if (not math.isfinite(r)) or r <= 0.0 or r > self.align_left_max:
            r = self.align_left_max
        r = max(0.0, min(r, self.align_left_max))
        self.align_left = r
        self.align_left_stamp = time.monotonic()

    def on_align_right(self, msg: Range):
        self.align_right_max = float(msg.max_range) if msg.max_range > 0.0 else self.align_right_max
        r = float(msg.range)
        if (not math.isfinite(r)) or r <= 0.0 or r > self.align_right_max:
            r = self.align_right_max
        r = max(0.0, min(r, self.align_right_max))
        self.align_right = r
        self.align_right_stamp = time.monotonic()

    def on_align_done(self, _msg: Empty):
        self.align_done = True
        if self.task_active and self.state == "ALIGNING":
            self.publish_event("align_done received")

    def publish_align_enable(self, enabled: bool):
        self.align_enable_pub.publish(Bool(data=enabled))

    def publish_leveling_enable(self, enabled: bool):
        self.leveling_enable_pub.publish(Bool(data=enabled))

    def _start_trigger(self, client, name: str):
        if self._pending_call is not None:
            return
        if not client.wait_for_service(timeout_sec=self.service_timeout_sec):
            self.transition("FAULT", f"{name}: service unavailable")
            return
        req = Trigger.Request()
        future = client.call_async(req)
        deadline = time.monotonic() + self.service_timeout_sec
        self._pending_call = (name, future, deadline)
        self.publish_event(f"{name}: request sent")

    def _poll_trigger(self):
        if self._pending_call is None:
            return None
        name, future, deadline = self._pending_call
        if time.monotonic() > deadline:
            self._pending_call = None
            self.transition("FAULT", f"{name}: timeout")
            return False
        if not isinstance(future, Future) or not future.done():
            return None
        resp = future.result()
        self._pending_call = None
        if resp is None:
            self.transition("FAULT", f"{name}: no response")
            return False
        if not resp.success:
            self.transition("FAULT", f"{name}: {resp.message}")
            return False
        self.publish_event(f"{name}: {resp.message}")
        return True

    def publish_leveling_cmd(self):
        # Keep LEVELING as a gentle fore-aft oscillation so the hopper load
        # redistributes without large yaw motion near the discharge tank.
        elapsed = time.time() - self.state_enter_time
        phase = int(elapsed / max(self.level_switch_period_sec, 0.1))
        direction = 1.0 if phase % 2 == 0 else -1.0
        cmd = Twist()
        cmd.linear.x = direction * abs(self.level_forward_speed)
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

    def stop_motion(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def _clamp(v: float, lo: float, hi: float):
        return max(lo, min(hi, v))

    def _ranges_fresh(self, timeout_sec: float = 0.8) -> bool:
        now = time.monotonic()
        return (
            self.align_left is not None
            and self.align_right is not None
            and (now - self.align_left_stamp) <= timeout_sec
            and (now - self.align_right_stamp) <= timeout_sec
        )

    def _publish_nav_debug(self, note: str = ""):
        now = time.monotonic()
        if now - self._last_nav_debug_time < 1.0:
            return
        self._last_nav_debug_time = now
        left = self.align_left if self.align_left is not None else float("nan")
        right = self.align_right if self.align_right is not None else float("nan")
        mean = 0.5 * (left + right) if (math.isfinite(left) and math.isfinite(right)) else float("nan")
        fresh = self._ranges_fresh()
        suffix = f" | {note}" if note else ""
        self.publish_event(
            "NAV_TO_PORT debug: "
            f"left={left:.2f} right={right:.2f} mean={mean:.2f} "
            f"fresh={fresh} target={self.prealign_target_distance:.2f}{suffix}"
        )

    @staticmethod
    def _wrap_angle(angle: float):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    @staticmethod
    def _yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _tf_nav_stage_specs(self):
        # Use a simple two-step geometric route in the same frame:
        # 1) go to a clear area below the station,
        # 2) line the body up under the outlet column,
        # 3) move straight into the final fixed docking pose.
        stages = []
        if self.nav_waypoint_enabled:
            stages.append(("approach_lower_clearance", self.nav_waypoint_x, self.nav_waypoint_y, self.nav_waypoint_yaw, False))
        if self.nav_waypoint2_enabled:
            stages.append(("align_under_port", self.nav_waypoint2_x, self.nav_waypoint2_y, self.nav_waypoint2_yaw, True))
        stages.append(("fixed_dock_pose", self.nav_goal_x, self.nav_goal_y, self.nav_goal_yaw, True))
        return stages

    def _tick_nav_to_port_tf(self):
        try:
            # Express the robot pose directly in the configured pre-docking
            # frame. This keeps the logic aligned with the user's intended
            # mental model: "drive to one pose near the tank, then align".
            tf = self.tf_buffer.lookup_transform(
                self.nav_goal_frame,
                self.tf_nav_base_frame,
                rclpy.time.Time(),
            )
        except TransformException as ex:
            self._publish_nav_debug(f"tf unavailable: {str(ex)[:60]}")
            # No TF available right now; allow fallback branch.
            return False

        stages = self._tf_nav_stage_specs()
        stage_label, goal_x, goal_y, goal_yaw, require_yaw = stages[self._tf_stage_index]

        robot_x = float(tf.transform.translation.x)
        robot_y = float(tf.transform.translation.y)
        robot_yaw = self._yaw_from_quaternion(tf.transform.rotation)

        final_stage = self._tf_stage_index == (len(self._tf_nav_stage_specs()) - 1)
        dist_y = abs(robot_y - goal_y)
        abs_yaw_err = abs(self._wrap_angle(goal_yaw - robot_yaw))
        final_pos_tol = 0.05 if (final_stage and not self.use_align_controller) else self.tf_nav_stage_position_tolerance
        final_yaw_tol = 0.12 if (final_stage and not self.use_align_controller) else max(self.tf_nav_stage_yaw_tolerance, 0.55)
        if final_stage:
            if self.use_align_controller:
                in_pose_handoff_window = (
                    abs(robot_x - goal_x) <= 0.12
                    and dist_y <= 0.10
                    and abs_yaw_err <= 0.70
                )
            else:
                in_pose_handoff_window = (
                    abs(robot_x - goal_x) <= final_pos_tol
                    and dist_y <= final_pos_tol
                    and abs_yaw_err <= final_yaw_tol
                )
            if in_pose_handoff_window:
                self.stop_motion()
                self._force_tf_final_stage = False
                if self.use_align_controller:
                    self.transition(
                        "ALIGNING",
                        f"arrived prealign window by direct pose handoff (x={robot_x:.2f}, y={robot_y:.2f}, yaw={robot_yaw:.2f})",
                    )
                else:
                    self.transition(
                        "HANDSHAKE",
                        f"fixed docking pose reached (x={robot_x:.2f}, y={robot_y:.2f}, yaw={robot_yaw:.2f})",
                    )
                return True
        if final_stage and self._ranges_fresh():
            mean_dist = 0.5 * (self.align_left + self.align_right)
            left_detected = self.align_left < (self.align_left_max - 0.02)
            right_detected = self.align_right < (self.align_right_max - 0.02)
            has_detection = left_detected or right_detected
            both_detected = left_detected and right_detected
            near_final_corridor = (
                abs(robot_x - goal_x) <= 0.60
                and abs(robot_y - goal_y) <= 0.14
            )
            if self.use_align_controller and both_detected and near_final_corridor and mean_dist <= self.prealign_target_distance:
                self.stop_motion()
                self._force_tf_final_stage = False
                self.transition(
                    "ALIGNING",
                    f"arrived prealign zone by direct range handoff ({mean_dist:.2f}m)",
                )
                return True
            edge_capture_handoff = (
                has_detection
                and near_final_corridor
                and abs_yaw_err <= 0.85
                and abs(robot_x - goal_x) <= 0.25
                and dist_y <= 0.12
            )
            if self.use_align_controller and edge_capture_handoff:
                self.stop_motion()
                self._force_tf_final_stage = False
                self.transition(
                    "ALIGNING",
                    "arrived prealign edge-capture window; let align_controller pull center",
                )
                return True

        err_x = goal_x - robot_x
        err_y = goal_y - robot_y
        dist = math.hypot(err_x, err_y)
        yaw_err = self._wrap_angle(goal_yaw - robot_yaw)

        # Transform the waypoint error into base coordinates for control.
        dx = math.cos(robot_yaw) * err_x + math.sin(robot_yaw) * err_y
        dy = -math.sin(robot_yaw) * err_x + math.cos(robot_yaw) * err_y

        stage_passed = False
        pos_reached = dist <= final_pos_tol
        if require_yaw and (not final_stage) and pos_reached:
            self._tf_stage_pos_locked = True
        pos_locked = require_yaw and (not final_stage) and self._tf_stage_pos_locked
        yaw_reached = abs(yaw_err) <= final_yaw_tol
        stage_reached = (pos_locked or pos_reached) and yaw_reached

        if stage_reached or stage_passed:
            if require_yaw and not stage_reached:
                pass
            elif (not require_yaw) or abs(yaw_err) <= self.tf_nav_stage_yaw_tolerance:
                self.stop_motion()
                completion_reason = "passed" if stage_passed and not stage_reached else "reached"
                self.publish_event(
                    f"NAV_TO_PORT(tf): stage complete {self._tf_stage_index + 1}/{len(stages)} "
                    f"label={stage_label} reason={completion_reason} "
                    f"rx={robot_x:.2f} ry={robot_y:.2f} yaw={robot_yaw:.2f}"
                )
                if self._tf_stage_index + 1 < len(stages):
                    self._tf_stage_index += 1
                    self._tf_stage_pos_locked = False
                    return None
                if self.use_align_controller:
                    self.transition(
                        "ALIGNING",
                        f"arrived prealign zone by direct predock pose (x={robot_x:.2f}, y={robot_y:.2f})",
                    )
                else:
                    self.transition(
                        "HANDSHAKE",
                        f"fixed predock pose reached (x={robot_x:.2f}, y={robot_y:.2f})",
                    )
                return True

        cmd = Twist()
        if require_yaw and not final_stage:
            # For the intermediate staging pose, avoid "orbiting" around the
            # waypoint. First reach the XY point, then rotate in place to the
            # requested staging yaw.
            if not pos_locked:
                heading_err = math.atan2(dy, max(dx, 0.05))
                cmd.angular.z = self._clamp(
                    self.tf_nav_yaw_sign * self.tf_nav_angular_k * heading_err,
                    -self.tf_nav_max_angular,
                    self.tf_nav_max_angular,
                )
                if dx <= -0.05 or abs(heading_err) > 1.2:
                    cmd.linear.x = 0.0
                else:
                    alignment = max(0.25, math.cos(heading_err))
                    cmd.linear.x = self._clamp(
                        self.tf_nav_linear_k * dist * alignment,
                        max(self.tf_nav_stage1_min_linear, 0.06),
                        self.tf_nav_max_linear,
                    )
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = self._clamp(
                    self.tf_nav_yaw_sign * self.tf_nav_angular_k * yaw_err,
                    -self.tf_nav_max_angular,
                    self.tf_nav_max_angular,
                )
            self.cmd_pub.publish(cmd)
            self._publish_nav_debug(
                f"tf stage={self._tf_stage_index + 1}/{len(stages)} label={stage_label} "
                f"robot=({robot_x:.2f},{robot_y:.2f},{robot_yaw:.2f}) "
                f"goal=({goal_x:.2f},{goal_y:.2f},{goal_yaw:.2f}) "
                f"base_err=({dx:.2f},{dy:.2f}) d={dist:.2f} yaw_err={yaw_err:.2f} "
                f"heading_err={math.atan2(dy, max(dx, 0.05)):.2f} "
                f"cmd_v={cmd.linear.x:.2f} cmd_w={cmd.angular.z:.2f}"
            )
            return None

        if final_stage and not self.use_align_controller:
            # Fixed docking mode: stop using "drive-and-turn" behavior near the
            # final pose. First reach the requested XY point, then rotate in
            # place to the final yaw, and only then mark the stage complete.
            if not pos_reached:
                heading_err = math.atan2(dy, max(dx, 0.05))
                cmd.angular.z = self._clamp(
                    self.tf_nav_yaw_sign * self.tf_nav_angular_k * heading_err,
                    -self.tf_nav_max_angular,
                    self.tf_nav_max_angular,
                )
                if dx <= -0.02 or abs(heading_err) > 1.1:
                    cmd.linear.x = 0.0
                else:
                    alignment = max(0.20, math.cos(heading_err))
                    cmd.linear.x = self._clamp(
                        0.8 * self.tf_nav_linear_k * dist * alignment,
                        0.04,
                        min(self.tf_nav_max_linear, 0.12),
                    )
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = self._clamp(
                    self.tf_nav_yaw_sign * self.tf_nav_angular_k * yaw_err,
                    -self.tf_nav_max_angular,
                    self.tf_nav_max_angular,
                )

            self.cmd_pub.publish(cmd)
            self._publish_nav_debug(
                f"tf stage={self._tf_stage_index + 1}/{len(stages)} label={stage_label} "
                f"robot=({robot_x:.2f},{robot_y:.2f},{robot_yaw:.2f}) "
                f"goal=({goal_x:.2f},{goal_y:.2f},{goal_yaw:.2f}) "
                f"base_err=({dx:.2f},{dy:.2f}) d={dist:.2f} yaw_err={yaw_err:.2f} "
                f"heading_err={math.atan2(dy, max(dx, 0.05)):.2f} "
                f"cmd_v={cmd.linear.x:.2f} cmd_w={cmd.angular.z:.2f}"
            )
            return None

        heading_err = math.atan2(dy, max(dx, 0.05))
        near_goal = dist <= 0.45
        position_centered = abs(err_y) <= 0.10 and abs(err_x) <= 0.22
        steer_err = yaw_err if (near_goal and position_centered) else heading_err
        cmd.angular.z = self._clamp(
            self.tf_nav_yaw_sign * self.tf_nav_angular_k * steer_err,
            -self.tf_nav_max_angular,
            self.tf_nav_max_angular,
        )

        if stage_reached:
            cmd.linear.x = 0.0
        elif near_goal:
            if not position_centered:
                if dx <= -0.02 or abs(heading_err) > 1.2:
                    cmd.linear.x = 0.0
                else:
                    alignment = max(0.20, math.cos(heading_err))
                    cmd.linear.x = self._clamp(
                        0.55 * self.tf_nav_linear_k * dist * alignment,
                        0.04,
                        min(self.tf_nav_max_linear, 0.10),
                    )
            elif dx <= 0.02 or abs(yaw_err) > 1.0:
                cmd.linear.x = 0.0
            else:
                cmd.linear.x = self._clamp(
                    0.6 * self.tf_nav_linear_k * dx,
                    0.04,
                    min(self.tf_nav_max_linear, 0.12),
                )
        else:
            if dx <= -0.05 or abs(heading_err) > 1.2:
                cmd.linear.x = 0.0
            else:
                alignment = max(0.25, math.cos(heading_err))
                cmd.linear.x = self._clamp(
                    self.tf_nav_linear_k * dist * alignment,
                    max(self.tf_nav_stage1_min_linear, 0.06),
                    self.tf_nav_max_linear,
                )

        self.cmd_pub.publish(cmd)
        self._publish_nav_debug(
            f"tf stage={self._tf_stage_index + 1}/{len(stages)} label={stage_label} "
            f"robot=({robot_x:.2f},{robot_y:.2f},{robot_yaw:.2f}) "
            f"goal=({goal_x:.2f},{goal_y:.2f},{goal_yaw:.2f}) "
            f"base_err=({dx:.2f},{dy:.2f}) d={dist:.2f} yaw_err={yaw_err:.2f} "
            f"heading_err={heading_err if dist > self.tf_nav_stage_position_tolerance else 0.0:.2f} "
            f"cmd_v={cmd.linear.x:.2f} cmd_w={cmd.angular.z:.2f}"
        )
        # TF controller has produced a command this tick.
        return None

    def _nav_stage_specs(self):
        stages = []
        if self.nav_waypoint_enabled:
            stages.append(
                (
                    "approach_lower_clearance",
                    self.nav_waypoint_frame,
                    self.nav_waypoint_x,
                    self.nav_waypoint_y,
                    self.nav_waypoint_yaw,
                )
            )
        if self.nav_waypoint2_enabled:
            stages.append(
                (
                    "align_under_port",
                    self.nav_waypoint2_frame,
                    self.nav_waypoint2_x,
                    self.nav_waypoint2_y,
                    self.nav_waypoint2_yaw,
                )
            )
        stages.append(("fixed_dock_pose", self.nav_goal_frame, self.nav_goal_x, self.nav_goal_y, self.nav_goal_yaw))
        return stages

    def _build_nav_goal(self, frame_id: str, x: float, y: float, yaw: float):
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        half = 0.5 * yaw
        pose.pose.orientation.z = math.sin(half)
        pose.pose.orientation.w = math.cos(half)
        goal.pose = pose
        return goal

    def _tick_nav_to_port_nav2(self, elapsed: float):
        stages = self._nav_stage_specs()
        total_stages = len(stages)
        stage_label, stage_frame, stage_x, stage_y, stage_yaw = stages[self._nav_stage_index]

        # If server isn't available early, fall back to local coarse approach.
        if not self._nav_started:
            if self.nav2_ac.wait_for_server(timeout_sec=0.05):
                goal = self._build_nav_goal(stage_frame, stage_x, stage_y, stage_yaw)
                self._nav_goal_future = self.nav2_ac.send_goal_async(goal)
                self._nav_started = True
                self.publish_event(
                    f"NAV_TO_PORT(nav2): goal sent stage={self._nav_stage_index + 1}/{total_stages} "
                    f"label={stage_label} frame={stage_frame} "
                    f"x={stage_x:.2f} y={stage_y:.2f} yaw={stage_yaw:.2f}"
                )
                return None
            if elapsed >= self.nav2_server_wait_sec:
                if self.nav2_unavailable_fallback:
                    self.publish_event("NAV_TO_PORT(nav2): server unavailable, fallback to coarse approach")
                    self._nav_fallback = True
                    return False
                self.transition(
                    "FAULT",
                    "NAV_TO_PORT(nav2): server unavailable (start_nav2_stack:=true or enable nav2_unavailable_fallback)",
                )
                return False
            return None

        # Wait for goal response
        if self._nav_result_future is None:
            if self._nav_goal_future is None or not self._nav_goal_future.done():
                return None
            goal_handle = self._nav_goal_future.result()
            if goal_handle is None or not goal_handle.accepted:
                if self.nav2_reject_fallback:
                    self.publish_event(
                        f"NAV_TO_PORT(nav2): goal rejected at stage={self._nav_stage_index + 1}/{total_stages}, "
                        "fallback to coarse approach"
                    )
                    self._nav_fallback = True
                    return False
                self.transition(
                    "FAULT",
                    f"NAV_TO_PORT(nav2): goal rejected at stage={self._nav_stage_index + 1}/{total_stages} ({stage_label})",
                )
                return False
            self._nav_result_future = goal_handle.get_result_async()
            self.publish_event(
                f"NAV_TO_PORT(nav2): goal accepted stage={self._nav_stage_index + 1}/{total_stages} label={stage_label}"
            )
            return None

        # Wait for action result
        if elapsed >= self.nav2_timeout_sec:
            self.transition(
                "FAULT",
                f"NAV_TO_PORT(nav2): timeout at stage={self._nav_stage_index + 1}/{total_stages} ({stage_label})",
            )
            return False
        if not self._nav_result_future.done():
            return None

        result_wrap = self._nav_result_future.result()
        status = result_wrap.status if result_wrap is not None else GoalStatus.STATUS_UNKNOWN
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.publish_event(
                f"NAV_TO_PORT(nav2): stage complete {self._nav_stage_index + 1}/{total_stages} label={stage_label}"
            )
            if self._nav_stage_index + 1 < total_stages:
                self._nav_stage_index += 1
                self._nav_goal_future = None
                self._nav_result_future = None
                self._nav_started = False
                return None
            if self.use_align_controller:
                self.transition("ALIGNING", "arrived prealign point (nav2)")
            else:
                self.transition("HANDSHAKE", "fixed predock pose reached (nav2)")
            return True
        if self._nav_stage_index + 1 >= total_stages and self.use_prealign:
            self.stop_motion()
            self._nav_goal_future = None
            self._nav_result_future = None
            self._nav_started = False
            self._nav_fallback = True
            self._force_tf_final_stage = True
            self._tf_stage_index = len(self._tf_nav_stage_specs()) - 1
            self.publish_event(
                f"NAV_TO_PORT(nav2): final stage failed status={status}, fallback to TF final docking "
                f"from label={stage_label}"
            )
            return False
        if self.nav2_fail_fallback:
            self.publish_event(
                f"NAV_TO_PORT(nav2): failed status={status} at stage={self._nav_stage_index + 1}/{total_stages}, "
                "fallback to coarse approach"
            )
            self._nav_fallback = True
            return False
        self.transition(
            "FAULT",
            f"NAV_TO_PORT(nav2): failed status={status} at stage={self._nav_stage_index + 1}/{total_stages} ({stage_label})",
        )
        return False

    def handle_abort(self):
        self.stop_motion()
        self._pending_call = None
        self.publish_align_enable(False)
        self.publish_leveling_enable(False)
        if self.discharge_started:
            # Best-effort stop; don't block abort flow.
            self._start_trigger(self.stop_discharge_cli, "stop_discharge(abort)")
            self._poll_trigger()
            self.discharge_started = False
        self._start_trigger(self.close_hatch_cli, "close_hatch(abort)")
        self._poll_trigger()
        self.task_active = False
        self.transition("ABORTED", "abort completed")

    def on_tick(self):
        self.publish_heartbeat()

        if self.abort_requested and self.state not in ("ABORTED", "DONE"):
            self.handle_abort()
            return

        if not self.task_active:
            return

        elapsed = time.time() - self.state_enter_time

        if self.state == "NAV_TO_PORT":
            if self.use_nav2_for_nav_to_port and not self._nav_fallback:
                nav_res = self._tick_nav_to_port_nav2(elapsed)
                if nav_res is not False:
                    self._publish_nav_debug("waiting nav2")
                    return
                # nav_res False means fallback requested or already faulted
                if self.state != "NAV_TO_PORT":
                    return

            # Fallback / no-nav2 path: local coarse approach from range sensors.
            if not self.use_prealign:
                if self.use_align_controller:
                    self.transition("ALIGNING", "prealign disabled")
                else:
                    self.transition("HANDSHAKE", "prealign disabled; use fixed docking pose")
                return
            if elapsed >= self.prealign_timeout_sec:
                self.transition("FAULT", "nav_to_port timeout")
                return

            if self.use_tf_nav_to_port or self._force_tf_final_stage:
                tf_res = self._tick_nav_to_port_tf()
                # True: reached target; None: TF controller already commanded.
                if tf_res is True or tf_res is None:
                    return
                # False: TF unavailable, continue to range fallback.

            if not self._ranges_fresh():
                cmd = Twist()
                cmd.linear.x = 0.1
                cmd.angular.z = 0.0
                self.cmd_pub.publish(cmd)
                self._publish_nav_debug("ranges not fresh, creep forward")
                return

            mean_dist = 0.5 * (self.align_left + self.align_right)
            diff = self.align_left - self.align_right
            has_detection = (
                self.align_left < (self.align_left_max - 0.02)
                or self.align_right < (self.align_right_max - 0.02)
            )
            if not math.isfinite(mean_dist) or not math.isfinite(diff):
                cmd = Twist()
                cmd.linear.x = 0.1
                cmd.angular.z = 0.0
                self.cmd_pub.publish(cmd)
                self._publish_nav_debug("invalid mean/diff, creep forward")
                return
            if mean_dist <= self.prealign_target_distance:
                self.stop_motion()
                if self.use_align_controller:
                    self.transition("ALIGNING", f"arrived prealign zone ({mean_dist:.2f}m)")
                else:
                    self.transition("HANDSHAKE", f"fixed predock pose reached ({mean_dist:.2f}m)")
                return

            # If both sensors are saturated at max range, the target is not detected yet.
            # Keep forward searching (do not reverse away from the station).
            if not has_detection:
                self._prealign_dir_sign = 1.0
                self._prealign_check_t0 = 0.0
                self._prealign_check_mean0 = None
                self._prealign_reversed_once = False

            # Auto reverse once only after the target is detected but distance stalls.
            if self.prealign_auto_reverse:
                now = time.time()
                if not has_detection:
                    pass
                elif self._prealign_check_t0 <= 0.0:
                    self._prealign_check_t0 = now
                    self._prealign_check_mean0 = mean_dist
                elif (now - self._prealign_check_t0) >= self.prealign_reverse_check_sec:
                    improved = (self._prealign_check_mean0 - mean_dist) > 0.03
                    if (not improved) and (not self._prealign_reversed_once):
                        self._prealign_dir_sign *= -1.0
                        self._prealign_reversed_once = True
                        self.publish_event(
                            "NAV_TO_PORT: no distance improvement, reverse coarse approach direction"
                        )
                    self._prealign_check_t0 = now
                    self._prealign_check_mean0 = mean_dist

            cmd = Twist()
            cmd.linear.x = self._prealign_dir_sign * self.prealign_forward_speed
            cmd.angular.z = self._clamp(
                self.prealign_yaw_gain * diff, -self.prealign_max_yaw, self.prealign_max_yaw
            )
            self.cmd_pub.publish(cmd)
            self._publish_nav_debug(
                f"cmd_v={cmd.linear.x:.2f} cmd_w={cmd.angular.z:.2f} diff={diff:.2f}"
            )
            return

        if self.state == "ALIGNING":
            if self.use_align_controller:
                if self.align_done:
                    self.align_done = False
                    self.transition("HANDSHAKE", "alignment done")
                elif elapsed >= self.align_timeout_sec:
                    self.transition("FAULT", "alignment timeout")
            elif elapsed >= self.align_wait_sec:
                self.transition("HANDSHAKE", "alignment done (timer fallback)")
            return

        if self.state == "HANDSHAKE":
            # V0 handshake: once the robot is aligned at the outlet, confirm the
            # command path is alive and proceed to outlet opening.
            self.transition("OPEN_HATCH", "filter-system handshake pass")
            return

        if self.state == "OPEN_HATCH":
            self._start_trigger(self.open_hatch_cli, "open_hatch")
            result = self._poll_trigger()
            if result is True:
                self.transition("START_DISCHARGE", "hatch opened")
            return

        if self.state == "START_DISCHARGE":
            self._start_trigger(self.start_discharge_cli, "start_discharge")
            result = self._poll_trigger()
            if result is True:
                self.discharge_started = True
                self.transition("LEVELING", "discharge started")
            return

        if self.state == "LEVELING":
            if not self.use_vision_leveling:
                self.publish_leveling_cmd()
            if elapsed >= self.level_duration_sec:
                self.stop_motion()
                self.transition("STOP_DISCHARGE", "grain distribution duration reached")
            return

        if self.state == "STOP_DISCHARGE":
            self._start_trigger(self.stop_discharge_cli, "stop_discharge")
            result = self._poll_trigger()
            if result is True:
                self.discharge_started = False
                self.transition("CLOSE_HATCH", "discharge stopped")
            return

        if self.state == "CLOSE_HATCH":
            self._start_trigger(self.close_hatch_cli, "close_hatch")
            result = self._poll_trigger()
            if result is True:
                self.transition("MOVE_TO_COOLING", "hatch closed")
            return

        if self.state == "MOVE_TO_COOLING":
            # Navigation to the cooling / waiting area is left as orchestration
            # only for V0. The state exists so later we can replace the assumed
            # arrival with a real navigation subtask.
            self.transition("COOLING_WAIT", "arrived cooling zone with loaded hopper (assumed)")
            return

        if self.state == "COOLING_WAIT":
            if self.last_temperature_c is not None:
                if self.last_temperature_c <= self.cooling_threshold_c:
                    self.transition("PACKAGING", f"temperature ready: {self.last_temperature_c:.1f}C")
            elif self.use_mock and elapsed >= self.mock_cooling_wait_sec:
                self.transition("PACKAGING", "mock cooling elapsed")
            return

        if self.state == "PACKAGING":
            if elapsed >= self.package_wait_sec:
                self.transition("MOVE_TO_RECOVERY", "bagging / packaging done")
            return

        if self.state == "MOVE_TO_RECOVERY":
            if elapsed >= self.recycle_wait_sec:
                self.task_active = False
                self.transition("DONE", "spent-grain receiving task completed")
            return

        if self.state == "FAULT":
            self.stop_motion()
            self.publish_align_enable(False)
            self.publish_leveling_enable(False)
            self._pending_call = None
            self.task_active = False
            return


def main():
    rclpy.init()
    node = MaltTaskStateMachine()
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
