import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")

    wheeltec_gazebo_dir = get_package_share_directory("wheeltec_robot_gazebo")
    slam_params_file = os.path.join(wheeltec_gazebo_dir, "config", "slam_toolbox_malt_async.yaml")
    nav2_dir = get_package_share_directory("wheeltec_nav2")
    # Use the upstream slam_toolbox (apt package) for simulation.
    # The vendor wrapper wheeltec_slam_toolbox depends on turn_on_wheeltec_robot (hardware bringup).
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    # Use Nav2 default RViz config (no RTABMap plugin dependency)
    rviz_config = os.path.join(
        get_package_share_directory("nav2_bringup"),
        "rviz",
        "nav2_default_view.rviz",
    )

    bt_xml = os.path.join(
        get_package_share_directory("nav2_bt_navigator"),
        "behavior_trees",
        "navigate_w_replanning_time.xml",
    )

    gazebo_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(wheeltec_gazebo_dir, "launch", "malt_gazebo_bringup.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "gui": gui,
            "verbose": "false",
            "start_filter_mock": "true",
            # Nav2/SLAM uses map->odom_combined; publish workcell frame in map
            "discharge_port_parent_frame": "map",
        }.items(),
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": slam_params_file,
        }.items(),
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, "launch", "bringup_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_slam": "true",
            "autostart": "true",
            "default_bt_xml_filename": bt_xml,
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Start Gazebo GUI (gzclient). Keep false for stability; use RViz for visualization.",
            ),
            gazebo_bringup,
            slam_toolbox,
            nav2_bringup,
            rviz,
        ]
    )
