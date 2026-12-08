"""HTTP → BT 的動作請求 bridge（搭配 graphen_bt 的 motion_request.xml）."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('graphen_http_bridge')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'http_bridge.yaml'),
            description='Parameter file for http_bridge'),
        Node(
            package='graphen_http_bridge',
            executable='http_bridge',
            name='http_bridge',
            output='screen',
            parameters=[LaunchConfiguration('params_file')]),
    ])
