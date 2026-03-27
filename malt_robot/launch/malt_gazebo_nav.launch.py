import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Gazebo world file path
    world_file = os.path.join(
        FindPackageShare('malt_robot').find('malt_robot'),
        'config',
        'malt_world.world'
    )

    # Launch Gazebo with the world file
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(FindPackageShare('gazebo_ros').find('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    # Launch robot state publisher
    robot_description_file = os.path.join(
        FindPackageShare('wheeltec_robot_urdf').find('wheeltec_robot_urdf'),
        'urdf',
        'mini_4wd_robot.urdf'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': open(robot_description_file).read()}]
    )

    # Launch navigation
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(FindPackageShare('wheeltec_robot_nav2').find('wheeltec_robot_nav2'), 'launch', 'wheeltec_nav2.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        nav2_launch
    ])