"""주행 한 번에 켜기: 글로벌 경로 발행 + DWA 장애물 회피 + pure pursuit.

bringup_real.launch.py와 localization_real.launch.py를 켜고 2D Pose Estimate를 찍은 뒤에 켭니다.

사용: ros2 launch my_limo_planner drive.launch.py
      최고속도:         ... max_speed:=0.8          (기본 1.0 m/s, 곡률 감속 하한 min_speed 기본 0.3)
      반대 방향으로:    ... direction:=1            (기본 -1 = CSV 반대 순서. RViz에서 보고 거꾸로 가면 바꿈)
      장애물 회피 없이: ... avoid:=false            (pure_pursuit_global 로 글로벌 경로만 따라감)
      다른 경로 파일:   ... csv:=/절대경로/traj_race_cl.csv

csv 인자를 주지 않으면 tools/make_global_path.sh가 가장 최근에 만든
src/Raceline-Optimization/outputs/<지도>/traj_race_cl.csv를 씁니다. 쓰는 파일은 시작할 때 출력됩니다.
Ctrl+C 하면 세 노드가 모두 꺼집니다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from my_limo_planner.workspace_files import newest_global_path


def generate_launch_description():
    csv = LaunchConfiguration('csv')
    direction = ParameterValue(LaunchConfiguration('direction'), value_type=int)
    speeds = {
        'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float),
        'min_speed': ParameterValue(LaunchConfiguration('min_speed'), value_type=float),
    }
    avoid = LaunchConfiguration('avoid')

    return LaunchDescription([
        DeclareLaunchArgument('csv', default_value=newest_global_path(),
                              description='글로벌 경로 CSV (기본: 가장 최근에 만든 것)'),
        DeclareLaunchArgument('max_speed', default_value='1.0', description='최고속도 (m/s)'),
        DeclareLaunchArgument('min_speed', default_value='0.3', description='곡률 감속 하한 (m/s)'),
        DeclareLaunchArgument('direction', default_value='-1',
                              description='1 = CSV 순서대로, -1 = 반대 순서로 주행'),
        DeclareLaunchArgument('avoid', default_value='true',
                              description='true = DWA 회피 + pure_pursuit, false = pure_pursuit_global'),
        LogInfo(msg=['[drive] 글로벌 경로: ', csv]),
        Node(package='my_limo_planner', executable='global_path_publisher', output='screen',
             parameters=[{'csv_path': csv}]),
        Node(package='my_limo_planner', executable='obstacle_dwa', output='screen',
             parameters=[{'path_direction': direction}], condition=IfCondition(avoid)),
        Node(package='my_limo_planner', executable='pure_pursuit', output='screen',
             parameters=[dict(speeds, path_direction=direction)], condition=IfCondition(avoid)),
        Node(package='my_limo_planner', executable='pure_pursuit_global', output='screen',
             parameters=[dict(speeds, path_direction=direction)], condition=UnlessCondition(avoid)),
    ])
