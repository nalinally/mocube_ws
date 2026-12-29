"""
シミュレータで計画を実行し、RViz で見る.

起動するもの: module_sim, state_estimator, move_server, rviz2, plan_executor (plan_delay 秒後)

  ros2 launch mocube_sim demo.launch.py plan_file:=$PWD/plan.json
  ros2 launch mocube_sim demo.launch.py plan_file:=$PWD/plan.json origin_id:=1  # 原点を ID1 に

計画の ID1 (原点) は、シミュレータでは origin_id のモジュールに付け替えて置く。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mocube_estimator.estimator import DEFAULT_ORIGIN_ID


def generate_launch_description():
    plan_file = LaunchConfiguration('plan_file')
    rviz_config = os.path.join(
        get_package_share_directory('mocube_sim'), 'rviz', 'mocube_sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'plan_file', description='plan で作った計画の JSON (絶対パス)。初期配置にも使う'),
        DeclareLaunchArgument(
            'ir_range', default_value='0.1',
            description='赤外線を受ける面の中心のずれ (一辺に対する割合)'),
        DeclareLaunchArgument(
            'snap_range', default_value='0.1',
            description='止まったモジュールを格子点に寄せる距離 (一辺に対する割合)。0 なら寄せない'),
        DeclareLaunchArgument(
            'sim_speed_gain_mm', default_value='2.5705',
            description='シミュレータの本当の速度係数 [mm/s/deg]。推定とずらして試せる'),
        DeclareLaunchArgument(
            'camera', default_value='false', description='カメラで測った位置もまねて出すか'),
        DeclareLaunchArgument(
            'sim_up_speed_ratio', default_value='1.0',
            description='シミュレータで、上向きに動くときの本当の速さの比 (荷重で遅くなるまね)'),
        DeclareLaunchArgument(
            'command_delay', default_value='0.0', description='指令が動きに効くまでの遅れ [s]'),
        DeclareLaunchArgument(
            'dead_faces', default_value="['']",
            description="赤外線を受けられない受信器 (例: \"['4f', '1u']\")"),
        DeclareLaunchArgument(
            'run_plan', default_value='true', description='plan_executor を起動するか'),
        DeclareLaunchArgument(
            'plan_delay', default_value='5.0',
            description='plan_executor を起動するまでの時間 [s] (RViz の起動を待つ)'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz を起動するか'),
        DeclareLaunchArgument(
            'origin_id', default_value=str(DEFAULT_ORIGIN_ID),
            description='原点に置いて固定するモジュールの ID (state_estimator などの origin_id)'),

        Node(
            package='mocube_sim', executable='module_sim', output='screen',
            parameters=[{
                'layout_file': plan_file,
                'ir_range': LaunchConfiguration('ir_range'),
                'snap_range': LaunchConfiguration('snap_range'),
                'speed_gain_mm': LaunchConfiguration('sim_speed_gain_mm'),
                'origin_id': LaunchConfiguration('origin_id'),
                'camera': LaunchConfiguration('camera'),
                'up_speed_ratio': ParameterValue(
                    LaunchConfiguration('sim_up_speed_ratio'), value_type=float),
                'command_delay': ParameterValue(
                    LaunchConfiguration('command_delay'), value_type=float),
                'dead_faces': LaunchConfiguration('dead_faces'),
            }]),
        Node(
            package='mocube_estimator', executable='state_estimator', output='screen',
            parameters=[{
                'origin_id': LaunchConfiguration('origin_id'),
                'up_speed_ratio': 1.0,  # シミュレータでは荷重で遅くならない
            }]),
        Node(
            package='mocube_executor', executable='move_server', output='screen',
            parameters=[{'up_speed_ratio': 1.0}]),
        Node(
            package='mocube_sim', executable='rviz_window', arguments=[rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz'))),
        TimerAction(
            period=LaunchConfiguration('plan_delay'),
            actions=[Node(
                package='mocube_planner', executable='plan_executor', output='screen',
                parameters=[{'plan_file': plan_file}],
                condition=IfCondition(LaunchConfiguration('run_plan')))]),
    ])
