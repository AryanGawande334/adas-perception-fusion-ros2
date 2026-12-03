import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_video = os.path.expanduser('~/adas_ws/data/dashcam.mp4')

    video_arg = DeclareLaunchArgument(
        'video_path',
        default_value=default_video,
        description='Path to input dashcam MP4 file',
    )

    video_path = LaunchConfiguration('video_path')

    gscam_node = Node(
        package='gscam',
        executable='gscam_node',
        name='dashcam_gscam',
        output='screen',
        parameters=[{
            'gscam_config': [
                'filesrc location=', video_path,
                ' ! decodebin ! videoscale ! video/x-raw,width=640,height=360 ! videoconvert'
            ],
            'frame_id': 'camera_link',
            'use_sensor_data_qos': True,
            'reopen_on_eof': True,
            'sync_sink': True,
        }],
    )

    canny_node = Node(
        package='adas_vision',
        executable='canny_edge_node',
        name='canny_edge_node',
        output='screen',
        parameters=[{
            'canny_low': 60.0,
            'canny_high': 150.0,
        }],
    )

    return LaunchDescription([
        video_arg,
        gscam_node,
        canny_node,
    ])
