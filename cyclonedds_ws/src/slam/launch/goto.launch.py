import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    slam_pkg = get_package_share_directory('slam')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'localization.launch.py')))

    goto = Node(
        package='slam',
        executable='goto_node',
        name='goto_node',
        output='screen',
    )

    return LaunchDescription([
        localization,
        goto,
    ])
