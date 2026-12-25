"""Closed-loop control over ROS 2 topics, shown in RViz.

    ros2 launch kuka_iiwa14_description closed_loop.launch.py
    ros2 launch kuka_iiwa14_description closed_loop.launch.py feedforward:=false
    ros2 launch kuka_iiwa14_description closed_loop.launch.py path:=line

Four nodes:
    iiwa_plant        integrates the joints, publishes /joint_states
    iiwa_controller   reads /joint_states, solves IK, publishes /joint_command
    robot_state_publisher   turns /joint_states into the TF tree
    rviz2             draws it

The loop is closed over DDS: nothing is passed in memory between the
controller and the plant.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('kuka_iiwa14_description')
    urdf = os.path.join(pkg, 'urdf', 'kuka_iiwa14.urdf')
    rviz = os.path.join(pkg, 'rviz', 'view.rviz')

    with open(urdf, 'r') as f:
        robot_description = f.read()

    path = LaunchConfiguration('path')
    radius = LaunchConfiguration('radius')
    stroke_time = LaunchConfiguration('stroke_time')
    feedforward = LaunchConfiguration('feedforward')

    return LaunchDescription([
        DeclareLaunchArgument('path', default_value='star',
                              description='star, line or hold'),
        DeclareLaunchArgument('radius', default_value='0.08',
                              description='path size in metres'),
        DeclareLaunchArgument('stroke_time', default_value='2.0',
                              description='seconds per stroke'),
        DeclareLaunchArgument('feedforward', default_value='true',
                              description='cancel servo lag (true/false)'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='kuka_iiwa14_description',
            executable='iiwa_plant.py',
            name='iiwa_plant',
            output='screen',
        ),
        Node(
            package='kuka_iiwa14_description',
            executable='iiwa_controller.py',
            name='iiwa_controller',
            output='screen',
            parameters=[{
                'path': path,
                'radius': radius,
                'stroke_time': stroke_time,
                'feedforward': feedforward,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz],
        ),
    ])
