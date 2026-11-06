"""The robot itself: drivers (real or simulated), robot model, odometry.

  ros2 launch scout_bringup robot.launch.py                 # the real car
  ros2 launch scout_bringup robot.launch.py mode:=sim       # the simulator

Real: rplidar_node + base_bridge on /dev/elegoo (+ imu_node with imu:=true,
      for a robot that has an I2C IMU; the stock ELEGOO V2/V3 car doesn't).
Sim:  scout_sim (world, motors, sensors, firmware logic) + the same base_bridge
      on the simulator's virtual serial port.
Both: robot_state_publisher, laser_odometry, EKF (odom -> base_footprint).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    geometry = LaunchConfiguration('geometry').perform(context)
    bringup = get_package_share_directory('scout_bringup')
    desc = get_package_share_directory('scout_description')
    hw = os.path.join(bringup, 'config', 'hardware.yaml')
    loc = os.path.join(bringup, 'config', 'localization.yaml')
    xacro = os.path.join(desc, 'urdf', 'scout.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro, ' geometry:=', geometry]), value_type=str)
    # sim: everything runs on the simulator's /clock (a jumpy wall clock can't hurt it)
    sim_time = {'use_sim_time': mode == 'sim'}
    imu = LaunchConfiguration('imu').perform(context).lower() == 'true'
    # mirrors: the lidar driver publishes scan_raw, mirror_filter turns it into scan
    mirrors = LaunchConfiguration('mirrors').perform(context).lower() == 'true'
    lidar_out = [('scan', 'scan_raw')] if mirrors else []
    # the EKF fuses the gyro's yaw rate only when there is one
    ekf_imu = {
        'imu0': '/imu/data',
        'imu0_config': [False] * 11 + [True] + [False] * 3,
        'imu0_queue_size': 20,
        'imu0_remove_gravitational_acceleration': True,
    } if imu else {}

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}, sim_time], output='screen'),
    ]
    if imu:
        # gyro + lidar: an EKF fuses them and owns odom -> base_footprint
        nodes += [
            Node(package='scout_odometry', executable='laser_odometry', name='laser_odometry',
                 parameters=[loc, sim_time], output='screen'),
            Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                 parameters=[loc, ekf_imu, sim_time], output='screen'),
        ]
    else:
        # lidar only (the stock car): the scan matcher's own pose is the odometry.
        # An EKF re-integrating its 10 Hz velocities added lag and heading error.
        nodes.append(
            Node(package='scout_odometry', executable='laser_odometry', name='laser_odometry',
                 parameters=[loc, {'publish_tf': True, 'odom_frame': 'odom'}, sim_time],
                 output='screen'))
    if mode == 'real':
        nodes += [
            # restart if the lidar isn't plugged in yet or the USB link drops
            Node(package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
                 parameters=[hw], remappings=lidar_out, output='screen', respawn=True,
                 respawn_delay=3.0),
            # it reconnects to the Uno by itself; this only covers a crash
            Node(package='scout_base', executable='base_bridge', name='base_bridge',
                 parameters=[hw], output='screen', respawn=True, respawn_delay=2.0),
        ]
        if imu:
            nodes.append(Node(package='scout_base', executable='imu_node', name='imu_node',
                              parameters=[hw], output='screen'))
    elif mode == 'sim':
        world = LaunchConfiguration('world').perform(context)
        if not world.endswith('.yaml'):
            world = os.path.join(get_package_share_directory('scout_sim'), 'worlds',
                                 world + '.yaml')
        nodes += [
            Node(package='scout_sim', executable='sim_node', name='scout_sim', output='screen',
                 remappings=lidar_out,
                 parameters=[{
                     'world_file': world,
                     'geometry_file': geometry,
                     'profile': int(LaunchConfiguration('profile').perform(context)),
                     'corner_sensors': LaunchConfiguration('corner_sensors').perform(
                         context).lower() == 'true',
                     'dock': LaunchConfiguration('dock').perform(context).lower() == 'true',
                     'pty_link': '/tmp/scout_sim_serial',
                     'imu': imu,
                 }]),
            Node(package='scout_base', executable='base_bridge', name='base_bridge',
                 parameters=[hw, {'port': '/tmp/scout_sim_serial'}, sim_time], output='screen'),
        ]
    else:
        raise RuntimeError(f'mode must be real or sim, not {mode!r}')
    if mirrors:
        nodes.append(Node(package='scout_hazards', executable='mirror_filter',
                          name='mirror_filter', parameters=[sim_time], output='screen'))
    return nodes


def generate_launch_description():
    desc = get_package_share_directory('scout_description')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='real', description='real or sim'),
        DeclareLaunchArgument('geometry',
                              default_value=os.path.join(desc, 'config', 'geometry.yaml')),
        DeclareLaunchArgument('world', default_value='studio',
                              description='sim: studio, apartment, or a path to a world yaml'),
        DeclareLaunchArgument('profile', default_value='3',
                              description='sim: kit profile, 3 = V2/V3 (digital IR), 4 = V4'),
        DeclareLaunchArgument('corner_sensors', default_value='false',
                              description='sim: fit the optional corner drop sensors'),
        DeclareLaunchArgument('dock', default_value='true',
                              description='sim: lay a dock strip under the start position'),
        DeclareLaunchArgument('mirrors', default_value='false',
                              description='find mirrors with sonar + lidar and keep the fake'
                                          ' rooms behind them out of the scan'),
        DeclareLaunchArgument('imu', default_value='false',
                              description='the robot has an I2C IMU (the stock V2/V3 car does'
                                          ' not); in sim, simulate one'),
        OpaqueFunction(function=setup),
    ])
