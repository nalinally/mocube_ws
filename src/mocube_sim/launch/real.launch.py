"""
実機で計画を実行し、位置推定の結果を RViz で見る (demo.launch.py の実機版).

起動するもの: device_manager, state_estimator, move_server, estimate_viz, rviz2,
             plan_executor (run_plan:=true のとき、plan_delay 秒後),
             ros2 bag record (record:=true のとき)

  ros2 launch mocube_sim real.launch.py
  ros2 launch mocube_sim real.launch.py record:=true                       # rosbag に記録
  ros2 launch mocube_sim real.launch.py run_plan:=true plan_file:=$PWD/plan.json

記録した rosbag は replay.launch.py で RViz に流して見られる。
"""

from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 記録するトピック。replay.launch.py で推定の結果を見るのに要るもの + 推定の入力
RECORD_TOPICS = [
    '/modules',
    '/servo_commands',
    '/module_states',
    '/estimate/markers',
    '/tf',
    '/rosout',
]


def _record(context):
    """bag_dir の下に日時の名前で記録を始める."""
    if LaunchConfiguration('record').perform(context).lower() not in ('true', '1'):
        return []
    bag_dir = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('bag_dir').perform(context)))
    os.makedirs(bag_dir, exist_ok=True)
    output = os.path.join(bag_dir, datetime.now().strftime('%Y%m%d_%H%M%S'))
    return [
        LogInfo(msg=f'rosbag に記録します: {output}'),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', output, '--topics', *RECORD_TOPICS],
            output='screen'),
    ]


def generate_launch_description():
    plan_file = LaunchConfiguration('plan_file')
    rviz_config = os.path.join(
        get_package_share_directory('mocube_sim'), 'rviz', 'mocube_real.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'plan_file', default_value='',
            description='plan で作った計画の JSON (絶対パス)。run_plan:=true のときだけ使う'),
        DeclareLaunchArgument(
            'run_plan', default_value='false',
            description='plan_executor を起動するか (実機が動くので既定は false)'),
        DeclareLaunchArgument(
            'plan_delay', default_value='5.0',
            description='plan_executor を起動するまでの時間 [s] (RViz の起動を待つ)'),
        DeclareLaunchArgument(
            'initial_positions_file', default_value='',
            description='state_estimator の初期配置 (YAML)。空なら赤外線で見えた順に置く'),
        DeclareLaunchArgument(
            'speed_gain_mm', default_value='0.2',
            description='state_estimator の速度係数 [mm/s/deg]'),
        DeclareLaunchArgument(
            'device_manager', default_value='true',
            description='device_manager を起動するか (別に起動しているなら false)'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz を起動するか'),
        DeclareLaunchArgument(
            'record', default_value='false', description='rosbag に記録するか'),
        DeclareLaunchArgument(
            'bag_dir', default_value='~/.ros/mocube/bags',
            description='rosbag を置くディレクトリ。この下に日時の名前で作る'),

        Node(
            package='mocube_bridge', executable='device_manager', output='screen',
            condition=IfCondition(LaunchConfiguration('device_manager'))),
        Node(
            package='mocube_estimator', executable='state_estimator', output='screen',
            parameters=[{
                'initial_positions_file': LaunchConfiguration('initial_positions_file'),
                'speed_gain_mm': LaunchConfiguration('speed_gain_mm'),
            }]),
        Node(package='mocube_executor', executable='move_server', output='screen'),
        Node(package='mocube_sim', executable='estimate_viz', output='screen'),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=_record),
        TimerAction(
            period=LaunchConfiguration('plan_delay'),
            actions=[Node(
                package='mocube_planner', executable='plan_executor', output='screen',
                parameters=[{'plan_file': plan_file}],
                condition=IfCondition(LaunchConfiguration('run_plan')))]),
    ])
