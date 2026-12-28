"""
real.launch.py で記録した rosbag を再生し、位置推定の結果を RViz で、電流などを PlotJuggler で見る.

  ros2 launch mocube_sim replay.launch.py bag:=$HOME/.ros/mocube/bags/電流_20261215_170000.mcap
  ros2 launch mocube_sim replay.launch.py bag:=$(ls -t ~/.ros/mocube/bags/*.mcap | head -1)  # 最新
  ros2 launch mocube_sim replay.launch.py bag:=... rate:=2.0     # 2 倍速
  ros2 launch mocube_sim replay.launch.py bag:=... plotjuggler:=false

bag は .mcap のファイルでも、前の形式 (<日時>/ のディレクトリ) でもよい。

推定は記録したもの (/module_states, /estimate/markers) をそのまま流す。計算し直さない。
記録した /rosout のテキストログは log_overlay が RViz の左下に出す (記録したときの時刻つき)。
PlotJuggler は plotjuggler/mocube.xml のレイアウトで開き、.mcap なら再生を待たずにファイルを直接読む
(ディレクトリの bag はレイアウトだけ開く)。
ほかのノードと混ざらないよう、実機の launch は止めてから使う。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def plotjuggler_arguments(layout, bag):
    """起動する PlotJuggler の引数を返す. bag が .mcap のファイルなら -d で直接読む."""
    arguments = ['-n', '-l', layout]
    if bag.endswith('.mcap') and os.path.isfile(bag):
        arguments += ['-d', bag]
    return arguments


def _plotjuggler(context, layout):
    bag = os.path.abspath(os.path.expanduser(LaunchConfiguration('bag').perform(context)))
    return [Node(
        package='plotjuggler', executable='plotjuggler',
        arguments=plotjuggler_arguments(layout, bag),
        condition=IfCondition(LaunchConfiguration('plotjuggler')))]


def generate_launch_description():
    share = get_package_share_directory('mocube_sim')
    rviz_config = os.path.join(share, 'rviz', 'mocube_real.rviz')
    plotjuggler_layout = os.path.join(share, 'plotjuggler', 'mocube.xml')

    return LaunchDescription([
        DeclareLaunchArgument('bag', description='再生する rosbag (.mcap かディレクトリ)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='再生の速さ (倍)'),
        DeclareLaunchArgument(
            'play_delay', default_value='3.0',
            description='再生を始めるまでの時間 [s] (RViz の起動を待つ)'),
        DeclareLaunchArgument(
            'plotjuggler', default_value='true', description='PlotJuggler を起動するか'),

        Node(package='mocube_sim', executable='rviz_window', arguments=[rviz_config]),
        Node(package='mocube_sim', executable='log_overlay'),
        OpaqueFunction(function=_plotjuggler, kwargs={'layout': plotjuggler_layout}),
        TimerAction(
            period=LaunchConfiguration('play_delay'),
            actions=[ExecuteProcess(
                cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'),
                     '--rate', LaunchConfiguration('rate')],
                output='screen')]),
    ])
