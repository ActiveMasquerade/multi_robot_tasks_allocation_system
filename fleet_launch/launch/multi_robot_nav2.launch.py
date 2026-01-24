from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():

    pkg = FindPackageShare('fleet_launch')

    robots = ['robot1', 'robot2', 'robot3', 'robot4']

    nav2_params = PathJoinSubstitution([
        pkg,
        'config',
        'nav2_params.yaml'
    ])

    ld = LaunchDescription()

    for robot in robots:
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    pkg,
                    '/launch/bringup_one_robot.launch.py'
                ]),
                launch_arguments={
                    'namespace': robot,
                    'params_file': nav2_params
                }.items()
            )
        )

    return ld
