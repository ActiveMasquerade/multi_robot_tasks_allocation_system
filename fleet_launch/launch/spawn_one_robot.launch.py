import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 1. Setup Paths
    TURTLEBOT3_MODEL = "waffle"
    pkg_fleet_desc = get_package_share_directory('fleet_description')
    
    # Path to SDF (for Gazebo Spawner)
    sdf_path = os.path.join(
        pkg_fleet_desc,
        'models',
        f'turtlebot3_{TURTLEBOT3_MODEL}',
        'model.sdf'
    )

    # Path to URDF (for Robot State Publisher)
    urdf_path = os.path.join(
        pkg_fleet_desc,
        'urdf',
        f'turtlebot3_{TURTLEBOT3_MODEL}.urdf'
    )

    # Read URDF for RSP
    with open(urdf_path, 'r') as infp:
        robot_urdf_desc = infp.read()

    # 2. Setup Launch Configurations
    namespace = LaunchConfiguration('namespace')
    robot_name = LaunchConfiguration('robot_name')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    # 3. Declare Arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='robot1',
        description='Top-level namespace')

    declare_robot_name_cmd = DeclareLaunchArgument(
        'robot_name', default_value='robot1',
        description='Name of the robot')

    declare_x_position_cmd = DeclareLaunchArgument(
        'x_pose', default_value='0.0',
        description='X Position')

    declare_y_position_cmd = DeclareLaunchArgument(
        'y_pose', default_value='0.0',
        description='Y Position')

    # 4. Define Nodes
    
    # Robot State Publisher (Publishes TFs based on URDF)
    robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        parameters=[{
            'robot_description': robot_urdf_desc,
            'use_sim_time': True,
            'frame_prefix': [namespace, '/'] # Uncomment if TFs still clash
        }],
        output='screen'
    )

    # Gazebo Spawner (Spawns the SDF model)
    start_gazebo_ros_spawner_cmd = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', robot_name,
            '-file', sdf_path,
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-robot_namespace', namespace
        ],
        output='screen',
    )

    # 5. Build Launch Description
    ld = LaunchDescription()
    
    # Add Arguments
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_robot_name_cmd)
    ld.add_action(declare_x_position_cmd)
    ld.add_action(declare_y_position_cmd)
    
    # Add Nodes
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(start_gazebo_ros_spawner_cmd)

    return ld