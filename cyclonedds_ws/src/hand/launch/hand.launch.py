"""启动手势控制节点（默认用狗的前置相机识别）。

用法：
    ros2 launch hand hand.launch.py                       # 狗相机取帧（独立可用）
    ros2 launch hand hand.launch.py dry_run:=true         # 只识别不发布，先演练
    ros2 launch hand hand.launch.py source:=topic          # 复用 streaming_node 的压缩话题
    ros2 launch hand hand.launch.py source:=local camera_index:=0  # 电脑摄像头调试
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='robot',
            description='帧来源：robot=狗相机DDS取帧 / topic=订阅压缩话题 / local=本机摄像头'),
        DeclareLaunchArgument(
            'camera_index', default_value='0',
            description='local 模式的摄像头编号（/dev/videoN）'),
        DeclareLaunchArgument(
            'dry_run', default_value='false',
            description='true 时只打印识别结果，不向狗发布指令'),
        DeclareLaunchArgument(
            'cooldown', default_value='2.0',
            description='触发一次指令后的静默秒数'),
        Node(
            package='hand',
            executable='hand_node',
            output='screen',
            parameters=[{
                'source': LaunchConfiguration('source'),
                'camera_index': LaunchConfiguration('camera_index'),
                'dry_run': LaunchConfiguration('dry_run'),
                'cooldown': LaunchConfiguration('cooldown'),
            }],
        ),
    ])
