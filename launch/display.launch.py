import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# RViz reads the robot from this file (set once in RobotModel -> Description File)
URDF_PATH = '/tmp/omni_robot.urdf'


def generate_launch_description():
    pkg = get_package_share_directory('omni_robot')
    xacro_file = os.path.join(pkg, 'urdf', 'omni_robot.urdf.xacro')

    # expand the xacro into plain URDF and write a copy for RViz
    urdf = xacro.process_file(xacro_file).toxml()
    with open(URDF_PATH, 'w') as f:
        f.write(urdf)

    # use a saved RViz layout if one exists
    rviz_config = os.path.join(pkg, 'rviz', 'display.rviz')
    rviz_args = ['-d', rviz_config] if os.path.exists(rviz_config) else []

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf}],
        ),
        Node(
            package='omni_robot',
            executable='kinematics_node',
            name='kinematics_node',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=rviz_args,
        ),
    ])