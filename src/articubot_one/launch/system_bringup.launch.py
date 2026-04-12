from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_dir = get_package_share_directory('articubot_one')

    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # --- Hardware ---
    start_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'start_bantala.launch.py')
        )
    )

    # --- Localization (delay 35 sec) ---
    localization = TimerAction(
        period=35.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_dir, 'launch', 'localization_launch.py')
                ),
                launch_arguments={
                    'map': map_yaml,
                    'use_sim_time': use_sim_time
                }.items()
            )
        ]
    )

    # --- Navigation (delay 45 sec) ---
    navigation = TimerAction(
        period=45.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_dir, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time
                }.items()
            )
        ]
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(pkg_dir, 'maps', 'dorm1.yaml'),
            description='Full path to map yaml'
        ),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock'
        ),

        start_robot,
        localization,
        navigation,
    ])
