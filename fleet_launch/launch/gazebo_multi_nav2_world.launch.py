#!/usr/bin/env python3
"""
Gazebo + one namespaced Nav2 stack per robot, generated from robots.yaml.

NOTE:
Nav2 + multi-robot Gazebo requires strict startup ordering, so robots are
still brought up one after another: robot N+1 spawns only when robot N's
spawn_entity process exits, and the initial poses are published in a chain
after the last robot has spawned.  Keep that ordering when editing.

Adding a robot = one entry in fleet_common/resource/robots.yaml.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            GroupAction, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
import yaml


TURTLEBOT3_MODEL = 'waffle'


def load_robots(robots_file):
    """Return the robot entries of robots.yaml."""
    with open(robots_file, 'r') as f:
        return yaml.safe_load(f)['robots']


def robot_bringup(robot, ctx):
    """Spawn, state publisher and Nav2 for one robot (namespaced)."""
    name = robot['id']
    namespace = '/' + name
    spawn = robot.get('spawn', {})
    x, y = str(spawn.get('x', 0.0)), str(spawn.get('y', 0.0))
    yaw = str(spawn.get('yaw', 0.0))

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-file', ctx['model_sdf'],
            '-entity', name,
            '-robot_namespace', namespace,
            '-x', x, '-y', y, '-z', '0.01', '-Y', yaw,
            '-unpause',
        ],
        output='screen',
    )

    group = GroupAction([
        PushRosNamespace(namespace),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': ctx['use_sim_time'],
                         'publish_frequency': 10.0,
                         'robot_description': ctx['robot_desc']}],
            remappings=ctx['tf_remappings'],
        ),
        spawn_entity,
    ])

    # bringup_launch pushes the (absolute) namespace itself
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ctx['nav_launch_dir'], 'bringup_launch.py')),
        launch_arguments={
            'slam': 'False',
            'namespace': namespace,
            'use_namespace': 'True',
            'map': '',
            'map_server': 'False',
            'params_file': ctx['params_file'],
            'default_bt_xml_filename': os.path.join(
                get_package_share_directory('nav2_bt_navigator'),
                'behavior_trees', 'navigate_w_replanning_and_recovery.xml'),
            'autostart': 'true',
            'use_sim_time': ctx['use_sim_time'],
            'log_level': 'warn'}.items())

    return [group, nav2], spawn_entity


def robot_initial_pose(robot, enable_drive):
    """Publish the AMCL initial pose (and optionally start the drive node)."""
    namespace = '/' + robot['id']
    spawn = robot.get('spawn', {})
    yaw = float(spawn.get('yaw', 0.0))
    message = (
        '{header: {frame_id: map}, pose: {pose: {position: {'
        f'x: {float(spawn.get("x", 0.0))}, y: {float(spawn.get("y", 0.0))}, '
        'z: 0.1}, orientation: {x: 0.0, y: 0.0, '
        f'z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}'
        '}}, }}')

    initial_pose_cmd = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '-t', '3', '--qos-reliability',
             'reliable', namespace + '/initialpose',
             'geometry_msgs/PoseWithCovarianceStamped', message],
        output='screen'
    )
    drive = Node(
        package='turtlebot3_gazebo', executable='turtlebot3_drive',
        namespace=namespace, output='screen',
        condition=IfCondition(enable_drive),
    )
    return [initial_pose_cmd, drive], initial_pose_cmd


def generate_launch_description():
    ld = LaunchDescription()

    fleet_launch = get_package_share_directory('fleet_launch')
    fleet_common = get_package_share_directory('fleet_common')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    enable_drive = LaunchConfiguration('enable_drive', default='false')
    params_file = LaunchConfiguration('nav_params_file')

    ld.add_action(DeclareLaunchArgument(
        name='use_sim_time', default_value='true',
        description='Use simulator time'))
    ld.add_action(DeclareLaunchArgument(
        name='enable_drive', default_value='false',
        description='Enable robot drive node'))
    ld.add_action(DeclareLaunchArgument(
        'nav_params_file',
        default_value=os.path.join(fleet_launch, 'params', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all '
                    'launched nodes'))

    robots = load_robots(
        os.path.join(fleet_common, 'resource', 'robots.yaml'))

    urdf = os.path.join(
        fleet_launch, 'urdf', 'turtlebot3_' + TURTLEBOT3_MODEL + '.urdf')
    with open(urdf, 'r') as infp:
        robot_desc = infp.read()

    ctx = {
        'use_sim_time': use_sim_time,
        'robot_desc': robot_desc,
        'params_file': params_file,
        'nav_launch_dir': os.path.join(fleet_launch, 'launch',
                                       'nav2_bringup'),
        'model_sdf': os.path.join(fleet_launch, 'models',
                                  'turtlebot3_' + TURTLEBOT3_MODEL,
                                  'model.sdf'),
        'tf_remappings': [('/tf', 'tf'), ('/tf_static', 'tf_static')],
    }

    # -----------------------------
    # Gazebo + shared map server
    # -----------------------------
    world = os.path.join(fleet_launch, 'worlds', 'example.world')
    gazebo_ros = get_package_share_directory('gazebo_ros')
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items(),
    ))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
    ))

    ld.add_action(Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': os.path.join(
            fleet_common, 'maps', 'my_map.yaml')}],
        remappings=ctx['tf_remappings']))
    ld.add_action(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': True},
                    {'node_names': ['map_server']}]))

    # -----------------------------
    # Robots: spawn one after another
    # -----------------------------
    last_action = None
    for robot in robots:
        actions, spawn_entity = robot_bringup(robot, ctx)
        if last_action is None:
            for action in actions:
                ld.add_action(action)
        else:
            ld.add_action(RegisterEventHandler(OnProcessExit(
                target_action=last_action, on_exit=actions)))
        last_action = spawn_entity

    # -----------------------------
    # Initial poses, chained after the last spawn
    # -----------------------------
    for robot in robots:
        actions, initial_pose_cmd = robot_initial_pose(robot, enable_drive)
        ld.add_action(RegisterEventHandler(OnProcessExit(
            target_action=last_action, on_exit=actions)))
        last_action = initial_pose_cmd

    return ld
