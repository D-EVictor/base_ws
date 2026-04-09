from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    articubot_pkg = get_package_share_directory('articubot_one')
    ydlidar_pkg = get_package_share_directory('ydlidar_ros2_driver')

    launch_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(articubot_pkg, 'launch', 'launch_robot.launch.py')
        )
    )

    launch_lidar = TimerAction(
        period=15.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ydlidar_pkg, 'launch', 'ydlidar_launch.py')
                )
            )
        ]
    )


    # launch_camera = TimerAction(
    #     period=30.0,
    #     actions=[
    #         IncludeLaunchDescription(
    #             PythonLaunchDescriptionSource(
    #                 os.path.join(articubot_pkg, 'launch', 'camera.launch.py')
    #             )
    #         )
    #     ]
    # )

    return LaunchDescription([
        launch_robot,
        launch_lidar,
        # launch_camera
    ])
