"""Launch file for lg580p_gnss_driver: starts the single lg580p_node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        # Launch arguments
        DeclareLaunchArgument(
            'port',
            default_value='/dev/serial/by-id/usb-1a86_USB_Dual_Serial_5932003082-if00',
            description='Serial port for the LG580P receiver',
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='460800',
            description='Baud rate for the LG580P receiver',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='lg580p_link',
            description='frame_id for lg580p_node messages',
        ),
        DeclareLaunchArgument(
            'gnss_ofs_fwd',
            default_value='0.0',
            description='GNSS antenna-to-reference offset forward [m]',
        ),
        DeclareLaunchArgument(
            'gnss_ofs_left',
            default_value='0.0',
            description='GNSS antenna-to-reference offset left [m]',
        ),
        DeclareLaunchArgument(
            'gnss_ofs_up',
            default_value='0.0',
            description='GNSS antenna-to-reference offset up [m]',
        ),
        DeclareLaunchArgument(
            'gnss_ofs_yaw',
            default_value='0.0',
            description='GNSS baseline-to-vehicle yaw offset [deg]',
        ),

        # lg580p_node
        Node(
            package='lg580p_gnss_driver',
            executable='lg580p_node',
            name='lg580p_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'frame_id': LaunchConfiguration('frame_id'),
                'gnss_ofs_fwd': LaunchConfiguration('gnss_ofs_fwd'),
                'gnss_ofs_left': LaunchConfiguration('gnss_ofs_left'),
                'gnss_ofs_up': LaunchConfiguration('gnss_ofs_up'),
                'gnss_ofs_yaw': LaunchConfiguration('gnss_ofs_yaw'),
            }],
        ),
    ])
