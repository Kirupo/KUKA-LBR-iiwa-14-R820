"""Show the iiwa 14 in RViz with a slider per joint.

    ros2 launch kuka_iiwa14_description display.launch.py

robot_state_publisher reads the URDF and broadcasts the TF tree.
joint_state_publisher_gui gives one slider per revolute joint.
RViz starts with a saved config so the robot is already visible.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('kuka_iiwa14_description')
    urdf = os.path.join(pkg, 'urdf', 'kuka_iiwa14.urdf')
    rviz = os.path.join(pkg, 'rviz', 'view.rviz')

    with open(urdf, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz],
        ),
    ])
