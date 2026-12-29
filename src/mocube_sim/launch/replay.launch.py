"""
real.launch.py で記録した rosbag を再生し、位置推定の結果を RViz で、電流などを PlotJuggler で見る.

  ros2 launch mocube_sim replay.launch.py bag:=$HOME/.ros/mocube/bags/電流_20261215_170000.mcap
  ros2 launch mocube_sim replay.launch.py bag:=$(ls -t ~/.ros/mocube/bags/*.mcap | head -1)  # 最新
  ros2 launch mocube_sim replay.launch.py bag:=... rate:=2.0     # 2 倍速
  ros2 launch mocube_sim replay.launch.py bag:=... plotjuggler:=false

bag は .mcap のファイルでも、前の形式 (<日時>/ のディレクトリ) でもよい。

  ros2 launch mocube_sim replay.launch.py bag:=... reestimate:=true           # 推定をやり直す

rosbag と同じ名前の動画 (real.launch.py record:=true で撮ったもの) があれば、時刻を合わせて映す。

推定は記録したもの (/module_states, /estimate/markers) をそのまま流す。計算し直さない。
reestimate:=true では、記録した指令・受信・IMU から state_estimator が推定し直したものを流し、
同じ名前の動画があれば、位置を測り直して推定に使う。無いか video:=false なら、記録した測定を使う。
記録した推定は /recorded/module_states と /recorded/estimate/markers に流す。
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
from mocube_vision.reestimate import read_inputs, recorded_origin
from mocube_vision.video_player import find_video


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


def _play(context):
    bag = os.path.abspath(os.path.expanduser(LaunchConfiguration('bag').perform(context)))
    command = ['ros2', 'bag', 'play', bag, '--rate', LaunchConfiguration('rate').perform(context),
               '--clock', '100']
    actions = []
    simulated = {'use_sim_time': True}
    reestimates = LaunchConfiguration('reestimate').perform(context).lower() in ('true', '1')
    plays_video = LaunchConfiguration('video').perform(context).lower() in ('true', '1')
    # 動画から測り直すときは、記録した測定を流さない (二重になる)。動画が無ければ記録した測定を使う
    measures = reestimates and plays_video and find_video(bag) is not None
    if reestimates:
        # 推定の結果は、やり直したものと混ざらないように別の名前で流すか、流さない
        command += ['--exclude-regex',
                    '/mocube_[0-9]+/imu/data|/tf|/vision/used'
                    + ('|/vision/positions' if measures else ''), '--remap',
                    '/module_states:=/recorded/module_states',
                    '/estimate/markers:=/recorded/estimate/markers']
        origin = (int(LaunchConfiguration('origin_id').perform(context))
                  or recorded_origin(read_inputs(bag)))
        ratio = float(LaunchConfiguration('up_speed_ratio').perform(context))
        actions += [
            Node(package='mocube_estimator', executable='state_estimator', output='screen',
                 parameters=[simulated, {'origin_id': origin, 'up_speed_ratio': ratio}]),
            Node(package='mocube_sim', executable='estimate_viz',
                 parameters=[simulated, {'origin_id': origin}]),
        ]
    if plays_video:
        actions.append(Node(
            package='mocube_vision', executable='video_player', output='screen',
            parameters=[simulated, {'bag': bag, 'measure': measures}]))
    return actions + [TimerAction(
        period=LaunchConfiguration('play_delay'),
        actions=[ExecuteProcess(cmd=command, output='screen')])]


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
        DeclareLaunchArgument('rviz', default_value='true', description='RViz を起動するか'),
        DeclareLaunchArgument(
            'video', default_value='true', description='同じ名前の動画があれば映すか'),
        DeclareLaunchArgument(
            'reestimate', default_value='false', description='推定をやり直すか'),
        DeclareLaunchArgument(
            'origin_id', default_value='0',
            description='推定をやり直すときの、原点のモジュールの ID。0 なら記録したときと同じにする'),
        DeclareLaunchArgument(
            'up_speed_ratio', default_value='0.855',
            description='推定をやり直すときの、上向きの速さの比 (記録したときの値と揃える)'),

        Node(
            package='mocube_sim', executable='rviz_window', arguments=[rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(
            package='mocube_sim', executable='log_overlay',
            condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=_plotjuggler, kwargs={'layout': plotjuggler_layout}),
        OpaqueFunction(function=_play),
    ])
