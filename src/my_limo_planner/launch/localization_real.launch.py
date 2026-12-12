"""실제 LIMO 위치 추정: 저장한 지도 위에서 AMCL을 켜고, 화면이 있으면 RViz도 띄웁니다.

nav2_bringup의 localization_launch.py(map_server + amcl)를 실제 로봇 설정으로 부릅니다.
bringup_real.launch.py를 먼저 켜 두어야 합니다. SLAM(slam_real.launch.py)은 끄고 켜세요.

사용: ros2 launch my_limo_planner localization_real.launch.py
      다른 지도:  ... map:=/절대경로/지도.yaml
      RViz 끄기:  ... rviz:=false

map 인자를 주지 않으면 저장소 maps/ 폴더에서 가장 최근에 넣은(수정한) .yaml을 씁니다.
시험 날 받은 지도 파일을 maps/에 복사하면 그 지도가 바로 쓰입니다. 쓰는 지도는 시작할 때 출력됩니다.

RViz(설정 rviz/exam.rviz)는 이 터미널에 화면(DISPLAY)이 있을 때만 기본으로 켜집니다.
노트북에서 ssh로 켰다면 LIMO 화면이 없으므로 RViz는 노트북에서 따로 켭니다.
RViz에서 2D Pose Estimate로 로봇 위치와 방향을 찍어 주세요.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from my_limo_planner.workspace_files import newest_map


def generate_launch_description():
    share = get_package_share_directory('my_limo_planner')
    nav2_launch = os.path.join(
        get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=newest_map(),
                              description='지도 yaml 경로 (기본: maps/ 에서 가장 최근 것)'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'amcl_real.yaml'),
                              description='AMCL 설정 파일'),
        DeclareLaunchArgument('rviz', default_value='true' if os.environ.get('DISPLAY') else 'false',
                              description='RViz 띄우기 (기본: 화면이 있으면 true)'),
        LogInfo(msg=['[localization] 지도: ', LaunchConfiguration('map')]),
        IncludeLaunchDescription(
            nav2_launch,
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'false',
                'autostart': 'true',
            }.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'exam.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
