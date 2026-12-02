"""실제 LIMO 위치 추정: 저장한 지도 위에서 AMCL을 켭니다.

nav2_bringup의 localization_launch.py(map_server + amcl)를 실제 로봇 설정으로 부릅니다.
bringup_real.launch.py를 먼저 켜 두어야 합니다. SLAM(slam_real.launch.py)은 끄고 켜세요.

사용: ros2 launch my_limo_planner localization_real.launch.py
      다른 지도:  ros2 launch my_limo_planner localization_real.launch.py map:=/절대경로/지도.yaml

map 인자를 주지 않으면 저장소의 maps/real_map2.yaml을 씁니다.
로봇을 매핑 시작 위치에 같은 방향으로 두고 켜면 초기 위치가 자동으로 맞습니다.
아니면 RViz에서 2D Pose Estimate로 위치를 찍어 주세요.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration

DEFAULT_MAP = os.path.join('maps', 'real_map2.yaml')


def find_in_workspace(relative_path):
    # 노트북(ws_limo_humble)과 LIMO(limo_final)의 워크스페이스 위치가 달라서,
    # 이 파일 위치에서 위로 올라가며 maps/ 폴더를 찾습니다.
    directory = os.path.dirname(os.path.realpath(__file__))
    while True:
        candidate = os.path.join(directory, relative_path)
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(directory)
        if parent == directory:
            return os.path.join(os.getcwd(), relative_path)
        directory = parent


def generate_launch_description():
    share = get_package_share_directory('my_limo_planner')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=find_in_workspace(DEFAULT_MAP),
                              description='지도 yaml 경로'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'amcl_real.yaml'),
                              description='AMCL 설정 파일'),
        IncludeLaunchDescription(
            nav2_launch,
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'false',
                'autostart': 'true',
            }.items()),
    ])
