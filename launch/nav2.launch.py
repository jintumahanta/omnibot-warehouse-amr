import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('omni_robot')
    nav2_share = get_package_share_directory('nav2_bringup')

    # mode:=omni   -> the robot may slide sideways (holonomic)
    # mode:=locked -> same robot, but no sideways motion (must rotate like a car)
    params_file = [os.path.join(pkg, 'config', 'nav2_params_'),
                   LaunchConfiguration('mode'), '.yaml']

    # Navigation only: slam_toolbox (started separately) supplies /map and map->odom.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='omni',
                              description='omni or locked'),
        nav2,
    ])
