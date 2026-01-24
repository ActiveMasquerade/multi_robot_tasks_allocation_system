from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fleet_management',
            executable='task_executor',
            namespace='robot1',
            output='screen'
        )
    ])
