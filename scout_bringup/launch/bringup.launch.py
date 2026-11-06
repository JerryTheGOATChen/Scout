"""Everything: robot + SLAM + Nav2 + hazards + exploration mission.

  ros2 launch scout_bringup bringup.launch.py                         # the real car
  ros2 launch scout_bringup bringup.launch.py mode:=sim               # simulator, studio
  ros2 launch scout_bringup bringup.launch.py mode:=sim world:=apartment corner_sensors:=true
  ros2 launch scout_bringup bringup.launch.py mission:=false          # map by teleop

View it: Foxglove at ws://<robot>:8765 (foxglove:=true, the default) or rviz:=true.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('scout_bringup')
    desc = get_package_share_directory('scout_description')
    launch_dir = os.path.join(bringup, 'launch')

    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments={k: LaunchConfiguration(v) for k, v in args.items()}.items())

    args = [
        DeclareLaunchArgument('mode', default_value='real', description='real or sim'),
        DeclareLaunchArgument('geometry',
                              default_value=os.path.join(desc, 'config', 'geometry.yaml')),
        DeclareLaunchArgument('world', default_value='studio'),
        DeclareLaunchArgument('profile', default_value='3'),
        DeclareLaunchArgument('corner_sensors', default_value='false'),
        DeclareLaunchArgument('dock', default_value='true'),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('mirrors', default_value='false'),
        DeclareLaunchArgument('mission', default_value='true'),
        DeclareLaunchArgument('hazard_file', default_value=''),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=PythonExpression(["'true' if '", LaunchConfiguration('mode'),
                                            "' == 'sim' else 'false'"])),
    ]
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription(args + [
        include('robot.launch.py', mode='mode', geometry='geometry', world='world',
                profile='profile', corner_sensors='corner_sensors', dock='dock', imu='imu',
                mirrors='mirrors'),
        include('slam.launch.py', use_sim_time='use_sim_time'),
        # Nav2's servers come up now; nav_starter activates them once SLAM's
        # map -> odom transform exists
        include('nav.launch.py', geometry='geometry', use_sim_time='use_sim_time'),
        # the mission waits for Nav2 by itself
        TimerAction(period=5.0, actions=[
            include('explore.launch.py', mission='mission', hazard_file='hazard_file',
                    use_sim_time='use_sim_time')]),
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             parameters=[{'port': 8765, 'send_buffer_limit': 50000000}, sim_time],
             condition=IfCondition(LaunchConfiguration('foxglove'))),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(bringup, 'rviz', 'scout.rviz')],
             parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
