from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution, EnvironmentVariable

def generate_launch_description():

    world = PathJoinSubstitution([
        FindPackageShare('fleet_launch'),
        'worlds',
        'example.world'
    ])

    gazebo_model_path = EnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        default_value=PathJoinSubstitution([
            FindPackageShare('fleet_description'),
            'models'
        ])
    )

    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                '-s', 'libgazebo_ros_factory.so',
                world
            ],
            additional_env={
                'GAZEBO_MODEL_PATH': gazebo_model_path
            },
            output='screen'
        )
    ])
