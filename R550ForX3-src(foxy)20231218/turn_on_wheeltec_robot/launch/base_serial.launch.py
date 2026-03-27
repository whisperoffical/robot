from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
import launch_ros.actions

#def launch(launch_descriptor, argv):
def generate_launch_description():

    akmcar = LaunchConfiguration('akmcar', default='false')
    usart_port_name = LaunchConfiguration('usart_port_name', default='/dev/wheeltec_controller')
    serial_baud_rate = LaunchConfiguration('serial_baud_rate', default='115200')
    robot_frame_id = LaunchConfiguration('robot_frame_id', default='base_footprint')
    odom_frame_id = LaunchConfiguration('odom_frame_id', default='odom_combined')
    cmd_vel = LaunchConfiguration('cmd_vel', default='/cmd_vel')
    akm_cmd_vel = LaunchConfiguration('akm_cmd_vel', default='ackermann_cmd')
    product_number = LaunchConfiguration('product_number', default='0')

    return LaunchDescription([
        DeclareLaunchArgument(
            'akmcar',
            default_value='false',
            description='Whether to use Ackermann mode'),
        DeclareLaunchArgument(
            'usart_port_name',
            default_value='/dev/wheeltec_controller',
            description='Base controller serial device (e.g. /dev/ttyUSB0) or udev symlink'),
        DeclareLaunchArgument(
            'serial_baud_rate',
            default_value='115200',
            description='Base controller serial baud rate'),
        DeclareLaunchArgument(
            'robot_frame_id',
            default_value='base_footprint',
            description='Robot base frame id'),
        DeclareLaunchArgument(
            'odom_frame_id',
            default_value='odom_combined',
            description='Odometry frame id'),
        DeclareLaunchArgument(
            'cmd_vel',
            default_value='/cmd_vel',
            description='Command velocity topic'),
        DeclareLaunchArgument(
            'akm_cmd_vel',
            default_value='ackermann_cmd',
            description='Ackermann command topic (akmcar=true)'),
        DeclareLaunchArgument(
            'product_number',
            default_value='0',
            description='Vendor product_number parameter'),
#the default mode is akm
        launch_ros.actions.Node(
            condition=IfCondition(akmcar),
            package='turn_on_wheeltec_robot', 
            executable='wheeltec_robot_node', 
            parameters=[{'usart_port_name': usart_port_name,
                'serial_baud_rate': serial_baud_rate,
                'robot_frame_id': robot_frame_id,
                'odom_frame_id': odom_frame_id,
                'cmd_vel': cmd_vel,
                'akm_cmd_vel': akm_cmd_vel,
                'product_number': product_number,}],
            remappings=[
                ('mobile_base/sensors/imu_data', '/imu/data_raw'),
                ('PowerVoltage', '/power'),
            ],),

        launch_ros.actions.Node(
            condition=IfCondition(akmcar),
            package='turn_on_wheeltec_robot', 
            executable='cmd_vel_to_ackermann_drive.py', 
            name='cmd_vel_to_ackermann_drive',
            ),
#the default mode is not akm
        launch_ros.actions.Node(
            condition=UnlessCondition(akmcar),
            package='turn_on_wheeltec_robot', 
            executable='wheeltec_robot_node', 
            parameters=[{'usart_port_name': usart_port_name,
                'serial_baud_rate': serial_baud_rate,
                'robot_frame_id': robot_frame_id,
                'odom_frame_id': odom_frame_id,
                'cmd_vel': cmd_vel,
                'akm_cmd_vel': 'none',
                'product_number': product_number,}],
            remappings=[
                ('mobile_base/sensors/imu_data', '/imu/data_raw'),
                ('PowerVoltage', '/power'),
            ],)


  ])
