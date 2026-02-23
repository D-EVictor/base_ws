from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='detect_person_yolo',
            executable='detect_person',
            output='screen'
        )
    ])
