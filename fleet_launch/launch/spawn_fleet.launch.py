#!/usr/bin/env python3
#
# Copyright 2026 FLEET ROBOTICS
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 1. Configuration variables
    launch_file_dir = os.path.join(get_package_share_directory('fleet_launch'), 'launch')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Define the fleet configuration
    # You can easily add more robots to this list
    robots = [
        {'name': 'robot1', 'x': '0.0', 'y': '0.0'},
        {'name': 'robot2', 'x': '2.0', 'y': '0.0'},
        {'name': 'robot3', 'x': '0.0', 'y': '2.0'},
        {'name': 'robot4', 'x': '2.0', 'y': '2.0'},
    ]

    # 2. Define Gazebo environment (Server + Client)
    # We use an empty world here, but you can point 'world' to a .world file
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': '', 'verbose': 'true'}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    # 3. Define the Robot Spawning Commands
    spawn_robot_cmds = []

    for r in robots:
        spawn_robot_cmds.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_file_dir, 'spawn_one_robot.launch.py')
                ),
                launch_arguments={
                    'robot_name': r['name'],
                    'namespace': r['name'],
                    'x_pose': r['x'],
                    'y_pose': r['y'],
                    'use_sim_time': use_sim_time,
                }.items()
            )
        )

    # 4. Create LaunchDescription and add actions
    ld = LaunchDescription()

   

    # Add the robot spawn commands
    for cmd in spawn_robot_cmds:
        ld.add_action(cmd)

    return ld