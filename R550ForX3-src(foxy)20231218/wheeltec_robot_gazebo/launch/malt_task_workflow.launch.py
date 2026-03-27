from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    pause = LaunchConfiguration("pause")
    start_filter_mock = LaunchConfiguration("start_filter_mock")
    use_mock = LaunchConfiguration("use_mock")
    auto_start = LaunchConfiguration("auto_start")
    use_align_controller = LaunchConfiguration("use_align_controller")
    use_vision_leveling = LaunchConfiguration("use_vision_leveling")
    use_hopper_load_sim = LaunchConfiguration("use_hopper_load_sim")
    start_nav2_stack = LaunchConfiguration("start_nav2_stack")
    nav2_use_static_map = LaunchConfiguration("nav2_use_static_map")
    static_map_yaml = LaunchConfiguration("static_map_yaml")
    use_nav2_for_nav_to_port = LaunchConfiguration("use_nav2_for_nav_to_port")
    nav2_unavailable_fallback = LaunchConfiguration("nav2_unavailable_fallback")
    nav2_reject_fallback = LaunchConfiguration("nav2_reject_fallback")
    nav2_fail_fallback = LaunchConfiguration("nav2_fail_fallback")
    use_tf_nav_to_port = LaunchConfiguration("use_tf_nav_to_port")
    nav_waypoint_enabled = LaunchConfiguration("nav_waypoint_enabled")
    nav_waypoint_frame = LaunchConfiguration("nav_waypoint_frame")
    nav_waypoint_x = LaunchConfiguration("nav_waypoint_x")
    nav_waypoint_y = LaunchConfiguration("nav_waypoint_y")
    nav_waypoint_yaw = LaunchConfiguration("nav_waypoint_yaw")
    nav_waypoint2_enabled = LaunchConfiguration("nav_waypoint2_enabled")
    nav_waypoint2_frame = LaunchConfiguration("nav_waypoint2_frame")
    nav_waypoint2_x = LaunchConfiguration("nav_waypoint2_x")
    nav_waypoint2_y = LaunchConfiguration("nav_waypoint2_y")
    nav_waypoint2_yaw = LaunchConfiguration("nav_waypoint2_yaw")
    nav_goal_frame = LaunchConfiguration("nav_goal_frame")
    nav_goal_x = LaunchConfiguration("nav_goal_x")
    nav_goal_y = LaunchConfiguration("nav_goal_y")
    nav_goal_yaw = LaunchConfiguration("nav_goal_yaw")
    tf_nav_yaw_sign = LaunchConfiguration("tf_nav_yaw_sign")
    discharge_port_parent_frame = LaunchConfiguration("discharge_port_parent_frame")
    heartbeat_period_sec = LaunchConfiguration("heartbeat_period_sec")

    pkg_share = get_package_share_directory("wheeltec_robot_gazebo")
    default_world = os.path.join(pkg_share, "worlds", "malt_brewery.world")
    slam_params_file = os.path.join(pkg_share, "config", "slam_toolbox_malt_async.yaml")
    slam_toolbox_share = get_package_share_directory("slam_toolbox")
    wheeltec_nav2_share = get_package_share_directory("wheeltec_nav2")
    default_static_map = os.path.join(wheeltec_nav2_share, "map", "malt_brewery_static.yaml")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "malt_gazebo_bringup.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "gui": gui,
            "world": world,
            "pause": pause,
            "start_filter_mock": start_filter_mock,
            "discharge_port_parent_frame": discharge_port_parent_frame,
        }.items(),
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": slam_params_file,
        }.items(),
        condition=UnlessCondition(nav2_use_static_map),
    )

    nav2_bringup_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_nav2_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_slam": "true",
            "autostart": "true",
            "params_file": os.path.join(wheeltec_nav2_share, "param", "wheeltec_params.yaml"),
            "default_bt_xml_filename": os.path.join(
                wheeltec_nav2_share, "param", "navigate_w_replanning_time.xml"
            ),
        }.items(),
        condition=UnlessCondition(nav2_use_static_map),
    )

    nav2_bringup_static = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_nav2_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_slam": "false",
            "map": static_map_yaml,
            "autostart": "true",
            "params_file": os.path.join(wheeltec_nav2_share, "param", "wheeltec_params.yaml"),
            "default_bt_xml_filename": os.path.join(
                wheeltec_nav2_share, "param", "navigate_w_replanning_time.xml"
            ),
        }.items(),
        condition=IfCondition(nav2_use_static_map),
    )

    # Delay navigation startup to let Gazebo finish spawn and publish odom->base TF.
    delayed_nav_stack = TimerAction(
        period=5.0,
        actions=[slam_toolbox, nav2_bringup_slam, nav2_bringup_static],
        condition=IfCondition(start_nav2_stack),
    )

    align_controller = Node(
        package="wheeltec_robot_gazebo",
        executable="align_controller.py",
        name="align_controller",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
    )

    leveling_vision_controller = Node(
        package="wheeltec_robot_gazebo",
        executable="leveling_vision_controller.py",
        name="leveling_vision_controller",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
    )

    hopper_load_simulator = Node(
        package="wheeltec_robot_gazebo",
        executable="hopper_load_simulator.py",
        name="hopper_load_simulator",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(use_hopper_load_sim),
    )

    state_machine = Node(
        package="wheeltec_robot_gazebo",
        executable="malt_task_state_machine.py",
        name="malt_task_state_machine",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"use_mock": use_mock},
            {"auto_start": auto_start},
            {"use_align_controller": use_align_controller},
            {"use_vision_leveling": use_vision_leveling},
            {"use_nav2_for_nav_to_port": use_nav2_for_nav_to_port},
            {"nav2_unavailable_fallback": nav2_unavailable_fallback},
            {"nav2_reject_fallback": nav2_reject_fallback},
            {"nav2_fail_fallback": nav2_fail_fallback},
            {"use_tf_nav_to_port": use_tf_nav_to_port},
            {"nav_waypoint_enabled": nav_waypoint_enabled},
            {"nav_waypoint_frame": nav_waypoint_frame},
            {"nav_waypoint_x": nav_waypoint_x},
            {"nav_waypoint_y": nav_waypoint_y},
            {"nav_waypoint_yaw": nav_waypoint_yaw},
            {"nav_waypoint2_enabled": nav_waypoint2_enabled},
            {"nav_waypoint2_frame": nav_waypoint2_frame},
            {"nav_waypoint2_x": nav_waypoint2_x},
            {"nav_waypoint2_y": nav_waypoint2_y},
            {"nav_waypoint2_yaw": nav_waypoint2_yaw},
            {"nav_goal_frame": nav_goal_frame},
            {"nav_goal_x": nav_goal_x},
            {"nav_goal_y": nav_goal_y},
            {"nav_goal_yaw": nav_goal_yaw},
            {"tf_nav_yaw_sign": tf_nav_yaw_sign},
            {"heartbeat_period_sec": heartbeat_period_sec},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("pause", default_value="false"),
            DeclareLaunchArgument("start_filter_mock", default_value="true"),
            DeclareLaunchArgument(
                "use_mock",
                default_value="true",
                description="Keep true in simulation; set false when replacing the mock filter-system interface with the real one.",
            ),
            DeclareLaunchArgument(
                "use_align_controller",
                default_value="false",
                description="Use dual range-sensor closed-loop alignment to place the receiving hopper at the discharge outlet.",
            ),
            DeclareLaunchArgument(
                "use_vision_leveling",
                default_value="false",
                description="Enable vision-guided leveling controller during LEVELING state.",
            ),
            DeclareLaunchArgument(
                "use_hopper_load_sim",
                default_value="true",
                description="Start virtual hopper mass/peak simulator driven by discharge flow and cmd_vel.",
            ),
            DeclareLaunchArgument(
                "start_nav2_stack",
                default_value="false",
                description="Start the navigation stack for outlet-approach navigation.",
            ),
            DeclareLaunchArgument(
                "nav2_use_static_map",
                default_value="false",
                description="Use static-map localization (map_server + AMCL + Nav2) instead of online SLAM when the navigation stack is started.",
            ),
            DeclareLaunchArgument(
                "static_map_yaml",
                default_value=default_static_map,
                description="Map YAML to load when nav2_use_static_map is true. Defaults to the generated malt_brewery static map.",
            ),
            DeclareLaunchArgument(
                "use_nav2_for_nav_to_port",
                default_value="false",
                description="Use NavigateToPose for the outlet-approach stage.",
            ),
            DeclareLaunchArgument(
                "nav2_unavailable_fallback",
                default_value="false",
                description="Fallback to local coarse approach if Nav2 server is unavailable.",
            ),
            DeclareLaunchArgument(
                "nav2_reject_fallback",
                default_value="false",
                description="Fallback to local coarse approach if Nav2 rejects the goal.",
            ),
            DeclareLaunchArgument(
                "nav2_fail_fallback",
                default_value="false",
                description="Fallback to local coarse approach if Nav2 returns failed status.",
            ),
            DeclareLaunchArgument(
                "use_tf_nav_to_port",
                default_value="true",
                description="Enable TF-based direct pre-docking pose control before ALIGNING takes over.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint_enabled",
                default_value="true",
                description="Use an intermediate map waypoint to go around the discharge station before the front-side pre-docking goal.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint_frame",
                default_value="odom_combined",
                description="Frame for waypoint 1, which moves the robot below the station into free space.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint_x",
                default_value="3.10",
                description="Waypoint 1 X. Moves the robot below the station while staying clear of the tank body.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint_y",
                default_value="-1.10",
                description="Waypoint 1 Y below the station, giving obstacle clearance before the side approach.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint_yaw",
                default_value="0.0",
                description="Waypoint 1 yaw. Default keeps the robot roughly moving along +X while staying below the station.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint2_enabled",
                default_value="true",
                description="Use a second fixed waypoint to line the body up under the outlet column before final docking.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint2_frame",
                default_value="odom_combined",
                description="Frame for waypoint 2 used by the scripted TF docking flow.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint2_x",
                default_value="3.80",
                description="Waypoint 2 X outside the tank body where the robot can safely rotate to the final parallel-to-Y staging pose.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint2_y",
                default_value="-1.10",
                description="Waypoint 2 Y below the outlet so the final segment can move mostly along +Y.",
            ),
            DeclareLaunchArgument(
                "nav_waypoint2_yaw",
                default_value="1.5708",
                description="Waypoint 2 yaw. Default pi/2 aligns the body parallel to world Y before the final docking move.",
            ),
            DeclareLaunchArgument(
                "discharge_port_parent_frame",
                default_value="odom_combined",
                description="Parent frame for discharge_port_frame. Use odom_combined for the default scripted docking flow; switch to map when SLAM/Nav2 map-based navigation is required.",
            ),
            DeclareLaunchArgument(
                "nav_goal_frame",
                default_value="odom_combined",
                description="Frame for the direct pre-docking goal. Use odom_combined for the scripted Gazebo flow; override to map when using Nav2 map-based approach.",
            ),
            DeclareLaunchArgument(
                "nav_goal_x",
                default_value="3.80",
                description="Fixed docking goal X. Default keeps the body safely to the side of the tank while staying under the outlet column.",
            ),
            DeclareLaunchArgument(
                "nav_goal_y",
                default_value="0.0",
                description="Fixed docking goal Y. Default keeps the front hopper under the outlet while the body remains parallel to the world Y axis.",
            ),
            DeclareLaunchArgument(
                "nav_goal_yaw",
                default_value="1.5708",
                description="Fixed docking yaw. Default pi/2 keeps the robot body parallel to world Y while the front hopper faces the outlet from below.",
            ),
            DeclareLaunchArgument(
                "tf_nav_yaw_sign",
                default_value="1.0",
                description="Yaw sign for TF-based NAV_TO_PORT (set to 1.0 or -1.0 based on turning direction).",
            ),
            DeclareLaunchArgument(
                "heartbeat_period_sec",
                default_value="5.0",
                description="Publish periodic HEARTBEAT messages on /malt_task_event so runtime visibility is easier during debugging.",
            ),
            DeclareLaunchArgument("auto_start", default_value="false"),
            sim,
            delayed_nav_stack,
            align_controller,
            leveling_vision_controller,
            hopper_load_simulator,
            state_machine,
        ]
    )
