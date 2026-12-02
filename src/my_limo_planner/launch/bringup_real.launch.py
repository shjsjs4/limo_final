"""실제 LIMO(Ackermann 모드) 매핑·주행용 bringup.

조교의 `ros2 launch wego teleop_launch.py` 대신 씁니다. 다른 점:
  - EKF가 config/ekf_real.yaml을 씁니다 (전진 속도는 바퀴, 회전은 IMU 자이로).
  - 카메라는 켜지 않습니다 (매핑과 경로 주행에 필요 없음).

사용: ros2 launch my_limo_planner bringup_real.launch.py
그다음 다른 창에서: ros2 launch my_limo_planner slam_real.launch.py

limo_base는 Ackermann 모드 오도메트리 패치(tools/patches/limo_base_ackermann_odom.patch)가
적용되어 있어야 /odom이 나옵니다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file):
    return IncludeLaunchDescription(
        os.path.join(get_package_share_directory(package), 'launch', launch_file))


def generate_launch_description():
    default_ekf = os.path.join(
        get_package_share_directory('my_limo_planner'), 'config', 'ekf_real.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('ekf_params', default_value=default_ekf,
                              description='robot_localization EKF 설정 파일'),
        include('limo_description', 'load_urdf.launch.py'),
        include('limo_base', 'limo_base.launch.py'),
        include('ydlidar_ros2_driver', 'ydlidar.launch.py'),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_odom',
            output='screen',
            parameters=[LaunchConfiguration('ekf_params')],
        ),
    ])
