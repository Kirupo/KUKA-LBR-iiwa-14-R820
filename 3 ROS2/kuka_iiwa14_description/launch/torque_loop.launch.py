"""Torque-level closed loop: every control law of the course slides, on the
full coupled CAD dynamics in MuJoCo.

    ros2 launch kuka_iiwa14_description torque_loop.launch.py                 (op_id, star)
    ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=pd path:=hold
    ros2 launch kuka_iiwa14_description torque_loop.launch.py law:=id_pid rviz:=false

  law   ijc rmrc | pd pd_g id_pd id_pid | op_pd_g op_pd_gx op_id
        (decentralized | centralized joint space | centralized operational space)
  path  star line hold
  rviz  true false        record  file.npy (optional log of t, q, qd, tau)

Nodes
  iiwa_plant              iiwa_mujoco_plant.py, servo:=torque. Applies the torques
                          it receives, 2 ms tick, publishes /joint_states and /clock.
  iiwa_torque_controller  the chosen law, one torque per state message (500 Hz).
  robot_state_publisher   TF for RViz.
  rviz2                   optional (rviz:=false for a headless run).

Everything runs on simulation time (use_sim_time) driven by the plant's /clock.
Needs:  pip install mujoco   (in Ubuntu / WSL)
"""
import os
import sys
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('kuka_iiwa14_description')
    urdf = os.path.join(pkg, 'urdf', 'kuka_iiwa14.urdf')
    rviz_cfg = os.path.join(pkg, 'rviz', 'view.rviz')
    with open(urdf, 'r') as f:
        robot_description = f.read()

    initial = LaunchConfiguration('initial_position')
    home = [math.radians(x) for x in (20.11, 39.14, 9.59, -50.22, -22.89, 49.55, -12.28)]
    law = LaunchConfiguration('law')
    path = LaunchConfiguration('path')
    radius = LaunchConfiguration('radius')
    stroke_time = LaunchConfiguration('stroke_time')
    rviz = LaunchConfiguration('rviz')
    record = LaunchConfiguration('record')
    sim = {'use_sim_time': True}

    # When launched by path from the project, use its controller even if
    # the installed workspace predates the welding-tip option.
    local = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'iiwa_torque_controller.py')
    controller = (dict(executable=sys.executable, arguments=['-B', local])
                  if os.path.isfile(local) else
                  dict(package='kuka_iiwa14_description', executable='iiwa_torque_controller.py'))
    local_plant = os.path.join(os.path.dirname(local), 'iiwa_mujoco_plant.py')
    plant = (dict(executable=sys.executable, arguments=['-B', local_plant])
             if os.path.isfile(local_plant) else
             dict(package='kuka_iiwa14_description', executable='iiwa_mujoco_plant.py'))
    return LaunchDescription([
        DeclareLaunchArgument('initial_position', default_value=str(home),
                              description='Seven starting joint angles in radians'),
        DeclareLaunchArgument('weld_tip', default_value='false'),
        DeclareLaunchArgument('law', default_value='op_id',
                              description='ijc rmrc pd pd_g id_pd id_pid op_pd_g op_pd_gx op_id'),
        DeclareLaunchArgument('path', default_value='star', description='star, line or hold'),
        DeclareLaunchArgument('radius', default_value='0.08', description='path size in metres'),
        DeclareLaunchArgument('stroke_time', default_value='2.0', description='seconds per stroke'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz (true/false)'),
        DeclareLaunchArgument('record', default_value='',
                              description='optional .npy file: t, q, qd, tau of every step, saved each lap'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}, sim]),
        Node(**plant,
             name='iiwa_plant', output='screen',
             parameters=[{'servo': 'torque', 'initial_position': initial}]),
        Node(**controller,
             name='iiwa_torque_controller', output='screen',
             parameters=[{'initial_position': initial, 'weld_tip': LaunchConfiguration('weld_tip'), 'law': law, 'path': path, 'radius': radius,
                          'stroke_time': stroke_time, 'record': record}, sim]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz_cfg], parameters=[sim], condition=IfCondition(rviz)),
    ])
