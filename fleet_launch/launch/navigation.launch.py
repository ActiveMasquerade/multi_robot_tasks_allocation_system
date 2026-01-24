import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(
        get_package_share_directory('fleet_launch'),
        'config',
        'nav2_params.yaml'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'namespace',
            default_value='robot1'
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'use_namespace': 'True',
                'slam': 'False',
                'map': '/root/ros2_ws/src/Fleet_commander_project/src/fleet_common/maps/my_map.yaml',
                'map_server': 'True',

                'params_file': params_file,
                'autostart': 'True',
                'use_sim_time': use_sim_time,
            }.items()
        )
    ])
