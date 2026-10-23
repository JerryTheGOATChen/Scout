"""Nav2 (only the servers this robot uses) + twist_mux.

Velocity path:
  controller / behaviors -> cmd_vel_nav_raw -> velocity_smoother -> cmd_vel_nav ┐
  safety supervisor (cmd_vel_safety), teleop (cmd_vel_teleop),                 ├ twist_mux
  mission docking (cmd_vel_behavior) ------------------------------------------ ┘
      -> cmd_vel_mux -> collision_monitor -> cmd_vel -> base_bridge -> Uno
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import yaml

NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server', 'velocity_smoother',
              'collision_monitor', 'bt_navigator']


def footprint_from_geometry(path):
    with open(path) as f:
        fp = yaml.safe_load(f)['footprint']
    hl, hw, xo = fp['length'] / 2, fp['width'] / 2, fp.get('x_offset', 0.0)
    pts = [[xo + hl, hw], [xo + hl, -hw], [xo - hl, -hw], [xo - hl, hw]]
    return '[' + ', '.join(f'[{x:.3f}, {y:.3f}]' for x, y in pts) + ']'


def setup(context):
    bringup = get_package_share_directory('scout_bringup')
    geometry = LaunchConfiguration('geometry').perform(context)
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'}
    params = RewrittenYaml(
        source_file=os.path.join(bringup, 'config', 'nav2.yaml'),
        param_rewrites={
            'footprint': footprint_from_geometry(geometry),
            'default_nav_to_pose_bt_xml': os.path.join(bringup, 'behavior_trees',
                                                       'scout_navigate.xml'),
        },
        convert_types=True)
    raw = [('cmd_vel', 'cmd_vel_nav_raw')]
    return [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params, sim_time], remappings=raw),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[params, sim_time]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[params, sim_time], remappings=raw),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[params, sim_time],
             remappings=[('cmd_vel', 'cmd_vel_nav_raw'), ('cmd_vel_smoothed', 'cmd_vel_nav')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[params, sim_time]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[params, sim_time]),
        # Not autostart: nav_starter starts Nav2 once map -> base_footprint
        # exists, or the costmaps fail to activate and bringup aborts.
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': False, 'node_names': NAV2_NODES, 'bond_timeout': 6.0},
                         sim_time]),
        Node(package='scout_mission', executable='nav_starter', name='nav_starter',
             output='screen', parameters=[sim_time]),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[os.path.join(bringup, 'config', 'twist_mux.yaml'), sim_time],
             remappings=[('cmd_vel_out', 'cmd_vel_mux')]),
    ]


def generate_launch_description():
    desc = get_package_share_directory('scout_description')
    return LaunchDescription([
        DeclareLaunchArgument('geometry',
                              default_value=os.path.join(desc, 'config', 'geometry.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
