"""Hazard mapper, safety supervisor, frontier explorer and (optionally) the mission."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('scout_bringup'), 'config', 'explore.yaml')
    mission = LaunchConfiguration('mission')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='true',
                              description='run the full mission (else start the explorer'
                                          ' yourself: ros2 service call /explorer/start'
                                          ' std_srvs/srv/Trigger)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('hazard_file', default_value='',
                              description='hazards.yaml from an earlier run'),
        Node(package='scout_hazards', executable='hazard_mapper', name='hazard_mapper',
             parameters=[params, {'load_file': LaunchConfiguration('hazard_file')}, sim_time],
             output='screen'),
        Node(package='scout_mission', executable='safety_supervisor', name='safety_supervisor',
             parameters=[params, sim_time], output='screen'),
        Node(package='scout_explore', executable='explorer', name='explorer',
             parameters=[params, sim_time], output='screen'),
        Node(package='scout_mission', executable='mission_manager', name='mission_manager',
             parameters=[params, sim_time], output='screen', condition=IfCondition(mission)),
    ])
