import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_ros.actions


def generate_launch_description():
        bringup_dir = get_package_share_directory('turn_on_wheeltec_robot')
        launch_dir = os.path.join(bringup_dir, 'launch')
        ekf_config = Path(bringup_dir, 'config', 'ekf.yaml')
        imu_config = Path(bringup_dir, 'config', 'imu.yaml')

        carto_slam = LaunchConfiguration('carto_slam', default='false')
        carto_slam_dec = DeclareLaunchArgument('carto_slam', default_value='false')

        usart_port_name = LaunchConfiguration('usart_port_name', default='/dev/wheeltec_controller')
        serial_baud_rate = LaunchConfiguration('serial_baud_rate', default='115200')
        product_number = LaunchConfiguration('product_number', default='0')
        usart_port_name_dec = DeclareLaunchArgument('usart_port_name', default_value='/dev/wheeltec_controller')
        serial_baud_rate_dec = DeclareLaunchArgument('serial_baud_rate', default_value='115200')
        product_number_dec = DeclareLaunchArgument('product_number', default_value='0')

        wheeltec_robot = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'base_serial.launch.py')),
                launch_arguments={
                        'akmcar': 'false',
                        'usart_port_name': usart_port_name,
                        'serial_baud_rate': serial_baud_rate,
                        'product_number': product_number,
                }.items(),
        )

        choose_car = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot_mode_description.launch.py')),
        )

        base_to_link = launch_ros.actions.Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='base_to_link',
                arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link'],
        )
        base_to_gyro = launch_ros.actions.Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='base_to_gyro',
                arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'gyro_link'],
        )

        imu_filter_node = launch_ros.actions.Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                parameters=[imu_config],
        )

        robot_ekf = launch_ros.actions.Node(
                condition=UnlessCondition(carto_slam),
                package='robot_localization',
                executable='ekf_node',
                parameters=[ekf_config],
                remappings=[('odometry/filtered', 'odom_combined')],
        )

        joint_state_publisher_node = launch_ros.actions.Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
        )

        ld = LaunchDescription()
        ld.add_action(carto_slam_dec)
        ld.add_action(usart_port_name_dec)
        ld.add_action(serial_baud_rate_dec)
        ld.add_action(product_number_dec)

        ld.add_action(wheeltec_robot)
        ld.add_action(base_to_link)
        ld.add_action(base_to_gyro)
        ld.add_action(joint_state_publisher_node)
        ld.add_action(choose_car)
        ld.add_action(imu_filter_node)
        ld.add_action(robot_ekf)

        return ld

