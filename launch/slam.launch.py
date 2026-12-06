import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription


def generate_launch_description():
    pkg = get_package_share_directory('omni_robot')
    slam_share = get_package_share_directory('slam_toolbox')

    # slam_toolbox's own launch file handles its lifecycle start-up
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(pkg, 'config', 'slam_params.yaml'),
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([slam])
