from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # Camera 0
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            namespace='camera0',
            output='screen',
            parameters=[{
                'video_device': '/dev/video0',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_frame_id': 'camera0_link_optical',
                'time_per_frame': [1, 15],  # 15 FPS
            }]
        ),

        # Camera 2
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            namespace='camera2',
            output='screen',
            parameters=[{
                'video_device': '/dev/video2',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_frame_id': 'camera2_link_optical',
                'time_per_frame': [1, 15],
            }]
        ),

        # Camera 4 (FIXED)
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            namespace='camera4',
            output='screen',
            parameters=[{
                'video_device': '/dev/video4',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_frame_id': 'camera4_link_optical',
                'time_per_frame': [1, 15],
            }]
        ),

    ])