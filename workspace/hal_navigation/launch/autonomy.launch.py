#!/usr/bin/env python3
# INFO:
# - One launch for the whole HAL-062 autonomy stack on the ZED 2i. Port of
#   ros2_docker_ws/src/hal_main/launch/full_autonomy.launch.py:
#     hal_description/description.launch.py   robot_state_publisher (URDF incl. ZED links)
#       or, with simulation:=true,
#     hal_simulation/simulation.launch.py     Gazebo + robot (same URDF, simulation variant) +
#                                             bridge publishing the ZED / IMU / GPS topics
#     hal_vslam/bringup.launch.py             ZED (publish_urdf:=false) + cuVSLAM + anti_teleport +
#                                             nvblox (nvblox:=false to skip)
#                                             simulation:=true -> no ZED wrapper, use_sim_time
#                                             use_mock_vio:=true -> mock_vio instead of cuVSLAM
#     hal_navigation/navigation.launch.py     Nav2 + planar_tf_broadcaster, after `vslam_delay` s
# - Not ported yet (were in full_autonomy.launch.py): hal_aruco detector + global_pos_from_aruco,
#   hal_god detector, GNSS watchdog / gnss_support / navsat_transform. Add them here when those
#   packages are ported.
# - The rover only moves when hal_communication wheel_mux relays /cmd_vel. In simulation /cmd_vel
#   drives the simulated rover directly (bridged to the gz DiffDrive,
#   hal_simulation ros_gz_bridge.yaml).
# - Every include is a scoped GroupAction: IncludeLaunchDescription does not scope launch
#   arguments, so e.g. 'rviz': 'false' given to hal_vslam would otherwise also switch off the
#   Nav2 rviz started later.
#
# ARGUMENTS (defaults: config/autonomy.yaml, command line overrides them):
# - simulation: true = start hal_simulation (Gazebo) instead of the bare description,
#   run hal_vslam / Nav2 on the simulated sensors with use_sim_time
# - use_mock_vio: simulation only, hal_vslam bringup starts mock_vio instead of cuVSLAM
# - headless: simulation only, Gazebo without GUI
# - location, params_file, cloud_topic -> navigation.launch.py
#   (relative params_file: from hal_navigation/config)
# - camera_name, nvblox, rviz -> hal_vslam bringup / rviz of hal_navigation
# - vslam_delay: seconds between hal_vslam bringup and Nav2 start

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def _launch(pkg, name):
    return PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(pkg), 'launch', name))


def _include(pkg, name, arguments, condition=None):
    """Include a launch file in its own launch-configuration scope."""
    return GroupAction(
        [IncludeLaunchDescription(_launch(pkg, name), launch_arguments=arguments.items())],
        scoped=True, condition=condition)


def _defaults():
    """Argument defaults from config/autonomy.yaml, as launch strings."""
    config_dir = os.path.join(get_package_share_directory('hal_navigation'), 'config')
    with open(os.path.join(config_dir, 'autonomy.yaml')) as f:
        config = yaml.safe_load(f)
    # YAML true/false -> 'true'/'false'
    defaults = {k: str(v).lower() if isinstance(v, bool) else str(v) for k, v in config.items()}
    defaults['params_file'] = os.path.join(config_dir, defaults['params_file'])
    return defaults


def generate_launch_description():
    d = _defaults()
    simulation = LaunchConfiguration('simulation')

    description = _include(
        'hal_description', 'description.launch.py',
        {'camera_name': LaunchConfiguration('camera_name')},
        condition=UnlessCondition(simulation))

    gazebo = _include(
        'hal_simulation', 'simulation.launch.py',
        {'headless': LaunchConfiguration('headless'),
         'rviz': 'false'},
        condition=IfCondition(simulation))

    vslam = _include(
        'hal_vslam', 'bringup.launch.py',
        {'camera_name': LaunchConfiguration('camera_name'),
         'simulation': simulation,
         'use_mock_vio': LaunchConfiguration('use_mock_vio'),
         'publish_urdf': 'false',
         'nvblox': LaunchConfiguration('nvblox'),
         'rviz': 'false'})

    navigation = _include(
        'hal_navigation', 'navigation.launch.py',
        {'location': LaunchConfiguration('location'),
         'params_file': LaunchConfiguration('params_file'),
         'cloud_topic': LaunchConfiguration('cloud_topic'),
         'use_sim_time': simulation,
         'rviz': LaunchConfiguration('rviz')})

    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value=d['simulation'],
                              description='true: Gazebo simulation (hal_simulation) instead of '
                                          'the rover; whole stack with use_sim_time'),
        DeclareLaunchArgument('use_mock_vio', default_value=d['use_mock_vio'],
                              description='Simulation only: mock_vio (Gazebo ground truth) instead of '
                                          'cuVSLAM'),
        DeclareLaunchArgument('headless', default_value=d['headless'],
                              description='Simulation only: Gazebo server without the GUI'),
        DeclareLaunchArgument('location', default_value=d['location']),
        DeclareLaunchArgument('params_file', default_value=d['params_file']),
        DeclareLaunchArgument('cloud_topic', default_value=d['cloud_topic']),
        DeclareLaunchArgument('camera_name', default_value=d['camera_name']),
        DeclareLaunchArgument('nvblox', default_value=d['nvblox']),
        DeclareLaunchArgument('vslam_delay', default_value=d['vslam_delay'],
                              description='Seconds to wait after hal_vslam before starting Nav2'),
        DeclareLaunchArgument('rviz', default_value=d['rviz']),
        description,
        gazebo,
        vslam,
        TimerAction(period=LaunchConfiguration('vslam_delay'), actions=[navigation]),
    ])
