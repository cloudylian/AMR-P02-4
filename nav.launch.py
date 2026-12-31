"""Navigasi: bringup + Nav2 (peta tersimpan + AMCL) + navigator rak untuk web."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SRC = os.environ.get('AMR_SRC', '/amr/ros_ws/src/amr_bringup')


def generate_launch_description():
    share = get_package_share_directory('amr_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(SRC, 'maps', 'peta.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'bringup.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': os.path.join(share, 'config', 'nav2_params.yaml'),
                'use_sim_time': 'false',
                'autostart': 'true'}.items()),
        Node(package='amr_bringup', executable='shelf_navigator', name='shelf_navigator',
             parameters=[{'shelves_file': os.path.join(SRC, 'config', 'shelves.yaml')}]),
    ])
