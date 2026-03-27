import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    verbose = LaunchConfiguration("verbose")
    pause = LaunchConfiguration("pause")
    robot_urdf = LaunchConfiguration("robot_urdf")
    discharge_port_parent_frame = LaunchConfiguration("discharge_port_parent_frame")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")
    start_filter_mock = LaunchConfiguration("start_filter_mock")

    pkg_share = get_package_share_directory("wheeltec_robot_gazebo")
    default_world = os.path.join(pkg_share, "worlds", "malt_brewery.world")
    # Default back to the minimal diff-drive model (fast and stable in Gazebo).
    default_robot_urdf = os.path.join(pkg_share, "urdf", "mini_4wd_gazebo.urdf")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={"world": world, "gui": gui, "verbose": verbose, "pause": pause}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            {"robot_description": ParameterValue(Command(["cat ", robot_urdf]), value_type=str)},
        ],
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity",
            "wheeltec_robot",
            "-topic",
            "robot_description",
            "-x",
            x,
            "-y",
            y,
            "-Y",
            yaw,
        ],
        output="screen",
    )

    # Provide a stable outlet frame in TF for docking / receiving logic.
    # This approximates the discharge port marker location in the world file.
    discharge_port_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="discharge_port_tf",
        arguments=[
            "3.45",
            "0",
            "0.95",
            "0",
            "0",
            "0",
            discharge_port_parent_frame,
            "discharge_port_frame",
        ],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        output="screen",
    )

    filter_mock = Node(
        package="wheeltec_robot_gazebo",
        executable="filter_system_mock.py",
        name="filter_system_mock",
        output="screen",
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(start_filter_mock),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument(
                "robot_urdf",
                default_value=default_robot_urdf,
                description="Absolute path to a URDF file to load into robot_state_publisher.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Start gzclient (GUI). Keep false for headless/stability.",
            ),
            DeclareLaunchArgument("verbose", default_value="false"),
            DeclareLaunchArgument(
                "pause",
                default_value="false",
                description="Start Gazebo paused. Keep false for normal simulation.",
            ),
            DeclareLaunchArgument(
                "discharge_port_parent_frame",
                default_value="odom_combined",
                description="Parent TF frame for discharge_port_frame (use map when Nav2 SLAM/localization is running).",
            ),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument(
                "start_filter_mock",
                default_value="true",
                description="Start the mock filter-system services for outlet open/close and discharge start/stop.",
            ),
            gazebo,
            robot_state_publisher,
            spawn_entity,
            discharge_port_tf,
            filter_mock,
        ]
    )
