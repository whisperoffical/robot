from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('embodied_robot_simulation')
    gazebo_share = get_package_share_directory('gazebo_ros')
    urdf_file = os.path.join(pkg_share, 'models', 'robot.urdf')
    gazebo_launch_file = os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
    entity_name = LaunchConfiguration('entity_name')
    gui = LaunchConfiguration('gui')
    spawn_z = LaunchConfiguration('spawn_z')

    return LaunchDescription([
        DeclareLaunchArgument(
            'entity_name',
            default_value='cleaning_robot',
            description='Name of the spawned robot entity'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start Gazebo client GUI'
        ),
        DeclareLaunchArgument(
            'spawn_z',
            default_value='0.08',
            description='Initial Z height for robot spawn'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch_file),
            launch_arguments={'gui': gui}.items()
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-file', urdf_file,
                '-entity', entity_name,
                '-z', spawn_z
            ],
            output='screen'
        ),
        Node(
            package='embodied_robot_simulation',
            executable='robot_controller.py',
            output='screen'
        )
    ])