import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # YAML 参数文件路径
    params_file = os.path.join(
        get_package_share_directory('velocity_visualizer'),
        'config',
        'params.yaml'
    )

    return LaunchDescription([
        Node(
            package='velocity_visualizer',
            executable='velocity_visualizer_node',
            name='velocity_visualizer',
            output='screen',
            parameters=[params_file],
        )
    ])
