#ros2 run nav2_map_server map_saver_cli -f ~/map
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    nav2_dir = get_package_share_directory('wheeltec_nav2')
    map_prefix = os.path.join(nav2_dir, 'map', 'WHEELTEC')

    map_saver = launch_ros.actions.Node(
        package='nav2_map_server',
        executable='map_saver_cli',
        output='screen',
        arguments=['-f', map_prefix],
        
        parameters=[{'save_map_timeout': 10000},
                    {'free_thresh_default':0.196}]

        )
    ld = LaunchDescription()

    ld.add_action(map_saver)

    return ld
 
