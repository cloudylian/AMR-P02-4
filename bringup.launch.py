"""Dasar robot: URDF (TF), odom->TF, LiDAR, dan rosbridge (untuk web)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('amr_bringup')
    with open(os.path.join(share, 'urdf', 'amr.urdf')) as f:
        urdf = f.read()

    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baud = LaunchConfiguration('lidar_baud')
    use_lidar = LaunchConfiguration('use_lidar')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        # RPLIDAR A1/A2M8: 115200, A2M12/A3/S1: 256000, C1/S2: 460800/1000000
        DeclareLaunchArgument('lidar_baud', default_value='115200'),
        DeclareLaunchArgument('use_lidar', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='amr_bringup', executable='odom_tf', name='odom_tf'),
        Node(package='rplidar_ros', executable='rplidar_node', name='rplidar',
             condition=IfCondition(use_lidar),
             parameters=[{'serial_port': lidar_port,
                          'serial_baudrate': lidar_baud,
                          'frame_id': 'laser',
                          'angle_compensate': True}]),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             name='rosbridge', parameters=[{'port': 9090}]),
    ])
