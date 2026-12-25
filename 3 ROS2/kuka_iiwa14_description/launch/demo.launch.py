"""Animate the iiwa 14 in RViz with no sliders -- the arm sweeps on its own.

    ros2 launch kuka_iiwa14_description demo.launch.py

Same as display.launch.py but joint_sweep.py drives /joint_states instead of
the slider GUI, so the arm moves as soon as RViz opens. This is the one to
show if you want motion without touching anything.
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
            package='kuka_iiwa14_description',
            executable='joint_sweep.py',
            name='joint_sweep',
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
