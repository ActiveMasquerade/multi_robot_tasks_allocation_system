#!/usr/bin/env python3
"""
Fleet management layer: location registry, task manager and (optionally)
one task executor per robot listed in robots.yaml.

Run after gazebo_multi_nav2_world.launch.py, e.g.:
  ros2 launch fleet_launch fleet_manager.launch.py
  ros2 launch fleet_launch fleet_manager.launch.py executors:=false
  ros2 launch fleet_launch fleet_manager.launch.py strategy:=fifo
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    robots_file = os.path.join(
        get_package_share_directory('fleet_common'), 'resource', 'robots.yaml')
    with open(robots_file, 'r') as f:
        robots = yaml.safe_load(f)['robots']

    executors = LaunchConfiguration('executors')
    strategy = LaunchConfiguration('strategy')
    metrics_csv = LaunchConfiguration('metrics_csv')
    use_sim_time = LaunchConfiguration('use_sim_time')

    ld = LaunchDescription([
        DeclareLaunchArgument(
            'executors', default_value='true',
            description='Also start one task_executor per robot'),
        DeclareLaunchArgument(
            'strategy', default_value='hungarian',
            description='Allocation strategy: hungarian | greedy | fifo'),
        DeclareLaunchArgument(
            'metrics_csv', default_value='',
            description='Append per-task timestamps to this CSV file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulator time'),
        Node(
            package='fleet_common', executable='location_registry',
            output='screen'),
        Node(
            package='fleet_management', executable='task_manager',
            output='screen',
            parameters=[{'robots_file': robots_file,
                         'allocation_strategy': strategy,
                         'metrics_csv': metrics_csv,
                         'use_sim_time': use_sim_time}]),
    ])

    for robot in robots:
        ld.add_action(Node(
            package='fleet_management', executable='task_executor',
            namespace=robot['id'], output='screen',
            condition=IfCondition(executors),
            parameters=[{'idle_location': robot['idle_location'],
                         'use_sim_time': use_sim_time}]))
    return ld
