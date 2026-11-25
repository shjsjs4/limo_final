"""실제 LIMO에서 지도를 만드는 런치 파일.

scan_fixer(/scan -> /scan_fixed)와 slam_toolbox를 함께 켭니다.
LIMO bringup(바퀴 오도메트리, 라이다, TF)은 먼저 따로 켜 두어야 합니다.

사용: ros2 launch my_limo_planner slam_real.launch.py
      다른 설정 파일: ros2 launch my_limo_planner slam_real.launch.py params_file:=/경로/파일.yaml
지도 저장: ros2 run nav2_map_server map_saver_cli -f ~/my_map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('my_limo_planner'), 'config', 'slam_real.yaml')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='slam_toolbox 설정 파일'),
        Node(
            package='my_limo_planner',
            executable='scan_fixer',
            name='scan_fixer',
            output='screen',
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file],
        ),
    ])
