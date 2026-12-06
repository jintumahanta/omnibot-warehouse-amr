"""Gazebo Harmonic + the omni robot.

  ros2 launch omni_robot gazebo.launch.py                       # wheels drive the robot
  ros2 launch omni_robot gazebo.launch.py drive_mode:=velocity  # old: VelocityControl base
  ros2 launch omni_robot gazebo.launch.py rviz:=false world:=omni_world

drive_mode:=wheels   physics: four omni wheels with roller friction and torque-limited PI speed
                     loops. Odometry = measured wheel speeds + IMU fused in an EKF (/odom, TF).
                     Gazebo's exact pose is published on /odom_gt for scoring only.
drive_mode:=velocity Gazebo moves the base directly and publishes a perfect /odom and TF.
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

URDF_PATH = '/tmp/omni_robot.urdf'   # RViz "Description File" reads this


def robot_nodes(context):
    pkg = get_package_share_directory('omni_robot')
    mode = LaunchConfiguration('drive_mode').perform(context)
    if mode not in ('wheels', 'velocity'):
        raise RuntimeError("drive_mode must be 'wheels' or 'velocity', got '%s'" % mode)

    xacro_file = os.path.join(pkg, 'urdf', 'omni_robot.urdf.xacro')
    urdf = xacro.process_file(xacro_file, mappings={'drive_mode': mode}).toxml()
    with open(URDF_PATH, 'w') as f:
        f.write(urdf)

    bridge_cfg = os.path.join(pkg, 'config',
                              'bridge_wheels.yaml' if mode == 'wheels' else 'bridge.yaml')

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        ),
        # base_link is at axle height: z = wheel radius (+2 mm) puts the wheels on the floor
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'omni_robot',
                       '-x', '0', '-y', '0', '-z', '0.052'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg}],
            output='screen',
        ),
        Node(
            package='omni_robot',
            executable='kinematics_node',
            name='kinematics_node',
            parameters=[{'use_sim': True, 'use_sim_time': True, 'drive_mode': mode}],
            output='screen',
        ),
    ]
    if mode == 'wheels':
        nodes.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[os.path.join(pkg, 'config', 'ekf.yaml')],
            remappings=[('odometry/filtered', '/odom')],
            output='screen',
        ))
    return nodes


def generate_launch_description():
    pkg = get_package_share_directory('omni_robot')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    worlds_dir = os.path.join(pkg, 'worlds')
    rviz_cfg = os.path.join(pkg, 'rviz', 'display.rviz')
    rviz_args = ['-d', rviz_cfg] if os.path.exists(rviz_cfg) else []

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r ', worlds_dir + '/', LaunchConfiguration('world'), '.sdf'],
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=rviz_args,
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz alongside Gazebo'),
        DeclareLaunchArgument('world', default_value='warehouse',
                              description='World file name in worlds/ (warehouse or omni_world)'),
        DeclareLaunchArgument('drive_mode', default_value='wheels',
                              description='wheels (physics, default) or velocity (old base)'),
        gazebo,
        OpaqueFunction(function=robot_nodes),
        rviz,
    ])
