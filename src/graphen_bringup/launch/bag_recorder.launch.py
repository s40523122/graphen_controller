"""以 bool 參數切換的 rosbag 錄製（rqt_reconfigure 中的 /bag_recorder → recording）."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('graphen_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'bag_recorder.yaml'),
            description='Parameter file for bag_recorder'),
        Node(
            package='graphen_bringup',
            executable='bag_recorder',
            name='bag_recorder',
            output='screen',
            # 結束時要等 ros2 bag record 寫完 bag，給足 SIGINT 之後的時間
            sigterm_timeout='15',
            parameters=[LaunchConfiguration('params_file')]),
    ])
