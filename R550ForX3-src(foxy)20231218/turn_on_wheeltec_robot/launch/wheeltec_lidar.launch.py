import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
        lslidar_dir = get_package_share_directory('lslidar_driver')
        lslidar_launch_dir = os.path.join(lslidar_dir, 'launch')

        ld14_dir = get_package_share_directory('ldlidar_sl_ros2')
        ld14_launch_dir = os.path.join(ld14_dir, 'launch')

        ld06_dir = get_package_share_directory('ldlidar_stl_ros2')
        ld06_launch_dir = os.path.join(ld06_dir, 'launch')

        lsm10_m10_uart = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsm10_uart_launch.py')),
        )

        lsm10_m10_net = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsm10_net_launch.py')),
        )

        lsm10_m10p_uart = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsm10p_uart_launch.py')),
        )

        lsm10_m10p_net = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsm10p_net_launch.py')),
        )

        lsn10 = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsn10_launch.py')),
        )

        lsn10p = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(lslidar_launch_dir, 'lsn10p_launch.py')),
        )

        ld14 = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ld14_launch_dir, 'ld14.launch.py')),
        )

        ld06 = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ld06_launch_dir, 'ld06.launch.py')),
        )

        ld = LaunchDescription()
        ld.add_action(lsm10_m10p_uart)

        return ld

