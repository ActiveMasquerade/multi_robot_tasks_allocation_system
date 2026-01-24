from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    pkg = FindPackageShare('fleet_launch')

    robots = [
        {'name': 'robot1', 'x': '0.0', 'y': '0.0','z':'0.05'},
        {'name': 'robot2', 'x': '2.0', 'y': '0.0','z':'0.05'},
        {'name': 'robot3', 'x': '0.0', 'y': '2.0','z':'0.05'},
        {'name': 'robot4', 'x': '2.0', 'y': '2.0','z':'0.05'},
    ]

    ld = LaunchDescription()

    for r in robots:
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    pkg,
                    '/launch/spawn_one_robot.launch.py'
                ]),
                launch_arguments={
                    'robot_name': r['name'],
                    'x_pose': r['x'],
                    'y_pose': r['y'],
                    'namespace': r['name']
                }.items()
            )
        )

    return ld
