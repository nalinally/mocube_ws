"""
real.launch.py で記録した rosbag を再生し、位置推定の結果を RViz で見る.

  ros2 launch mocube_sim replay.launch.py bag:=$HOME/.ros/mocube/bags/20261214_153000
  ros2 launch mocube_sim replay.launch.py bag:=... rate:=2.0     # 2 倍速

推定は記録したもの (/module_states, /estimate/markers) をそのまま流す。計算し直さない。
ほかのノードと混ざらないよう、実機の launch は止めてから使う。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('mocube_sim'), 'rviz', 'mocube_real.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('bag', description='再生する rosbag のディレクトリ'),
        DeclareLaunchArgument('rate', default_value='1.0', description='再生の速さ (倍)'),
        DeclareLaunchArgument(
            'play_delay', default_value='3.0',
            description='再生を始めるまでの時間 [s] (RViz の起動を待つ)'),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config]),
        TimerAction(
            period=LaunchConfiguration('play_delay'),
            actions=[ExecuteProcess(
                cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag'),
                     '--rate', LaunchConfiguration('rate')],
                output='screen')]),
    ])
