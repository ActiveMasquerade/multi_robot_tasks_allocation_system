import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    TURTLEBOT3_MODEL = "waffle"
    model_folder = f'turtlebot3_{TURTLEBOT3_MODEL}'
    fleet_desc_dir = get_package_share_directory('fleet_description')

    sdf_path = os.path.join(
        fleet_desc_dir,
        'models',
        model_folder,
        'model.sdf'
    )

    urdf_path = os.path.join(
        fleet_desc_dir,
        'urdf',
        f'turtlebot3_{TURTLEBOT3_MODEL}.urdf'
    )

    with open(urdf_path, 'r') as infp:
        robot_urdf_desc = infp.read()

    # Launch Configurations
    namespace = LaunchConfiguration('namespace')
    robot_name = LaunchConfiguration('robot_name')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    declare_args = [
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('robot_name', default_value='robot1'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
    ]

    # ROBOT STATE PUBLISHER
    # We add 'frame_prefix' so the URDF links (base_link, etc.) are unique.
    # We removed the remappings for /tf so they publish to the global /tf topic.
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        parameters=[{
            'robot_description': robot_urdf_desc,
            'use_sim_time': True,
            'frame_prefix': [namespace, '/'], 
        }],
        output='screen'
    )

    def spawn_patched_sdf(context):
        ns = namespace.perform(context)
        name = robot_name.perform(context)

        tree = ET.parse(sdf_path)
        root = tree.getroot()

        # PATCH 1: Plugins (Namespace and TF Frames)
        for plugin in root.iter('plugin'):
            # 1a. Patch the ROS namespace for topics
            ros = plugin.find('ros')
            if ros is None:
                ros = ET.SubElement(plugin, 'ros')
            
            ns_tag = ros.find('namespace')
            if ns_tag is None:
                ns_tag = ET.SubElement(ros, 'namespace')
            ns_tag.text = ns  # Sets the topic namespace (e.g. /robot1)

            # 1b. Patch the Frame IDs for TF
            # This ensures the diff_drive plugin publishes 'robot1/odom' -> 'robot1/base_footprint'
            # instead of the default 'odom' -> 'base_footprint'
            for odom_frame in plugin.iter('odometry_frame'):
                odom_frame.text = f'{ns}/odom'
            
            for base_frame in plugin.iter('robot_base_frame'):
                base_frame.text = f'{ns}/base_footprint'

        # Write to a temp file
        tmp_sdf = os.path.join(tempfile.gettempdir(), f'{name}.sdf')
        tree.write(tmp_sdf)

        return [
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-entity', name,
                    '-file', tmp_sdf,
                    '-x', x_pose.perform(context),
                    '-y', y_pose.perform(context),
                    '-z', '0.01',
                    '-robot_namespace', ns,
                ],
                output='screen'
            )
        ]

    ld = LaunchDescription()

    for arg in declare_args:
        ld.add_action(arg)

    ld.add_action(robot_state_publisher_node)
    ld.add_action(OpaqueFunction(function=spawn_patched_sdf))

    return ld