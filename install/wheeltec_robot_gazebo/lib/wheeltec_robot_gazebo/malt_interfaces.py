#!/usr/bin/env python3

"""
Centralized ROS interface names for the malt task flow.

Keep all topic, service, action, and frame ids in one place so logic can
change without chasing string literals across multiple files.
"""


class MaltInterfaces:
    # Topics
    TOPIC_TASK_STATE = "/malt_task_state"
    TOPIC_TASK_EVENT = "/malt_task_event"
    TOPIC_TASK_START = "/malt_task_start"
    TOPIC_TASK_ABORT = "/malt_task_abort"
    TOPIC_ALIGN_ENABLE = "/malt_align_enable"
    TOPIC_ALIGN_DONE = "/malt_align_done"
    TOPIC_LEVELING_ENABLE = "/malt_leveling_enable"
    TOPIC_ALIGN_LEFT = "/align_left/range"
    TOPIC_ALIGN_RIGHT = "/align_right/range"
    TOPIC_CMD_VEL = "/cmd_vel"
    TOPIC_TEMPERATURE = "/temperature"
    TOPIC_FILTER_STATE = "/filter_system/state"
    TOPIC_DISCHARGE_ACTIVE = "/discharge/active"
    TOPIC_DISCHARGE_RATE = "/discharge/rate_kgps"
    TOPIC_DISCHARGE_PROGRESS = "/discharge/progress"
    TOPIC_DISCHARGE_COMPLETE = "/discharge/complete"
    TOPIC_HOPPER_PEAK_X = "/hopper/peak_x"
    TOPIC_HOPPER_PEAK_H = "/hopper/peak_h"
    TOPIC_HOPPER_FILL_RATIO = "/hopper/fill_ratio"
    TOPIC_HOPPER_TOTAL_MASS = "/hopper/mass_total"
    TOPIC_HOPPER_LEFT_MASS = "/hopper/mass_left"
    TOPIC_HOPPER_RIGHT_MASS = "/hopper/mass_right"
    TOPIC_HOPPER_FRONT_MASS = "/hopper/mass_front"
    TOPIC_HOPPER_REAR_MASS = "/hopper/mass_rear"

    # Services
    SRV_OPEN_HATCH = "/open_hatch"
    SRV_CLOSE_HATCH = "/close_hatch"
    SRV_START_DISCHARGE = "/start_discharge"
    SRV_STOP_DISCHARGE = "/stop_discharge"

    # Actions
    ACTION_NAV_TO_POSE = "/navigate_to_pose"

    # Frames (defaults; still parameterized in nodes)
    FRAME_DISCHARGE_PORT = "discharge_port_frame"
    FRAME_BASE_FOOTPRINT = "base_footprint"
