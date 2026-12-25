"""The same closed loop as closed_loop.launch.py, on the full coupled dynamics.

    ros2 launch kuka_iiwa14_description mujoco_loop.launch.py
    ros2 launch kuka_iiwa14_description mujoco_loop.launch.py servo:=ijc
    ros2 launch kuka_iiwa14_description mujoco_loop.launch.py feedforward:=true

Identical to closed_loop.launch.py except for the plant: iiwa_mujoco_plant.py
integrates the arm's real mass matrix, Coriolis terms and gravity in MuJoCo
and runs a joint servo inside, the way the robot's cabinet does.

feedforward defaults to FALSE here. The controller's lead term 2v/wn cancels
the lag of an ideal PD joint; a servo with integral action already tracks a
ramp without lag, so the lead overshoots. Predicted for the star (offline
emulation of this exact loop):
    servo ctc_i, feedforward off : mean 1.9 mm, max 3.6 mm
    servo ctc_i, feedforward on  : mean 13.7 mm
    servo ijc,   feedforward off : mean 13.8 mm
Needs:  pip install mujoco   (in Ubuntu / WSL)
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
    servo = LaunchConfiguration('servo')

    return LaunchDescription([
        DeclareLaunchArgument('path', default_value='star', description='star, line or hold'),
        DeclareLaunchArgument('radius', default_value='0.08', description='path size in metres'),
        DeclareLaunchArgument('stroke_time', default_value='2.0', description='seconds per stroke'),
        DeclareLaunchArgument('feedforward', default_value='false',
                              description='controller lead term (true/false); false suits a servo with integral action'),
        DeclareLaunchArgument('servo', default_value='ctc_i', description='joint servo inside the plant: ctc_i or ijc'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        Node(package='kuka_iiwa14_description', executable='iiwa_mujoco_plant.py',
             name='iiwa_plant', output='screen',
             parameters=[{'servo': servo}]),
        Node(package='kuka_iiwa14_description', executable='iiwa_controller.py',
             name='iiwa_controller', output='screen',
             parameters=[{'path': path, 'radius': radius,
                          'stroke_time': stroke_time, 'feedforward': feedforward}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz]),
    ])
