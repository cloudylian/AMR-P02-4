"""Pemetaan: bringup + slam_toolbox. Jalankan robot keliling ruangan dengan teleop."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory('amr_bringup')
    slam_share = get_package_share_directory('slam_toolbox')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'bringup.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': os.path.join(share, 'config', 'slam.yaml'),
                'use_sim_time': 'false'}.items()),
    ])
