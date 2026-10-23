"""slam_toolbox, online async mapping, with config/slam.yaml.

In simulation (use_sim_time) map->odom is stamped 2 s ahead instead of 0.5 s.
slam_toolbox republishes that transform from a loop that sleeps on the
*system* clock, and WSL2's system clock steps back ~1.5 s every 30 s: each
step silences map->odom for that long, and every Nav2 TF lookup in that
window fails. A Raspberry Pi's clock doesn't step, so the real robot keeps 0.5 s.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    params = os.path.join(get_package_share_directory('scout_bringup'), 'config', 'slam.yaml')
    if use_sim_time == 'true':
        params = RewrittenYaml(source_file=params, param_rewrites={'transform_timeout': '2.0'},
                               convert_types=True)
    slam_launch = os.path.join(get_package_share_directory('slam_toolbox'), 'launch',
                               'online_async_launch.py')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch),
        launch_arguments={'slam_params_file': params, 'use_sim_time': use_sim_time,
                          'autostart': 'true'}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
