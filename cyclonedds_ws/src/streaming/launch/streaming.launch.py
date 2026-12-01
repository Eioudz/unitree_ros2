from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='streaming',
            executable='streaming_node',
            name='streaming_node',
            output='screen',
            parameters=[{
                'request_fps': 10.0,
                'http_port': 8080,
            }],
        ),
    ])
