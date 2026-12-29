"""
実機で計画を実行し、位置推定の結果を RViz で見る (demo.launch.py の実機版).

起動するもの: device_manager, state_estimator, move_server, estimate_viz, rviz2,
             log_overlay (/rosout のテキストログを RViz の左下に出す。rviz:=true のとき),
             PlotJuggler (plotjuggler:=true のときだけ。plotjuggler/mocube.xml のレイアウトで開き、
             「Start Streaming?」に Yes で ROS2 Topic Subscriber を始める。topic は /modules で OK),
             plan_executor (run_plan:=true のとき、plan_delay 秒後),
             rosbag の記録 (record:=true のとき),
             カメラの録画と画面録画 (record:=true のとき。video:=false・screen:=false でやめる)

  ros2 launch mocube_sim real.launch.py
  ros2 launch mocube_sim real.launch.py record:=true                       # rosbag に記録
  ros2 launch mocube_sim real.launch.py record:=true title:=電流の確認       # タイトルを聞かない
  ros2 launch mocube_sim real.launch.py run_plan:=true plan_file:=$PWD/plan.json
  ros2 launch mocube_sim real.launch.py tilt:=true                         # 立方体を IMU の傾きで傾ける
  ros2 launch mocube_sim real.launch.py origin_id:=1                        # 原点を ID1 に (既定は ID3)

rosbag は <bag_dir>/<年月日_時分秒>.mcap に記録する (ディレクトリにせず 1 ファイル)。
動画は video_dir (Windows のフォルダ) に同じ日時の名前で置く。カメラの最初のコマから 3 秒たつまで、
move_server は手を始めない (止まっている映像を残すため)。全サーボの脱力はいつでも効く。
Ctrl+C で全部が止まったあと、端末でタイトルを聞き、次の名前の先頭に <タイトル>_ をつける
(title:= を渡せば聞かずにそれをつける。空のまま Enter・Ctrl+C・Ctrl+D ならつけない)。
n / no (大文字小文字は問わない) と答えたら、全部消して残さない。
  - rosbag: <bag_dir>/<タイトル>_<年月日_時分秒>.mcap
  - device_manager のログ: ~/.ros/log/<タイトル>_python3_<pid>_<時刻>.log
  - カメラ: <video_dir>/<タイトル>_<年月日_時分秒>.mkv と .csv (各コマの時刻)
  - 画面録画: <video_dir>/<タイトル>_<年月日_時分秒>_PC.mkv と .csv
動画はそのあと裏で圧縮して Drive の 09_写真_動画 に置き、上がったのを確かめてから元の映像を消す
(archive:=false でやめる)。

記録した rosbag は replay.launch.py で RViz に流して見られる。PlotJuggler でも .mcap を直接開ける。
"""

import atexit
from datetime import datetime
import os
import re
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mocube_bridge.device_registry import DeviceRegistry, workspace_device_file
from mocube_bridge.log_title import discard, find_log_file, rename_with_title, wants_discard
from mocube_estimator.estimator import DEFAULT_ORIGIN_ID
from mocube_vision.archive import LOG as ARCHIVE_LOG, reserve
from rclpy.logging import get_logging_directory

STAMP = re.compile(r'\d{8}_\d{6}')

# 記録するトピック。replay.launch.py で推定の結果を見るのに要るもの + 推定の入力
RECORD_TOPICS = [
    '/modules',
    '/servo_commands',
    '/module_states',
    '/vision/positions',
    '/vision/used',
    '/estimate/markers',
    '/tf',
    '/rosout',
]


def _imu_topics():
    """台帳にある全モジュールの IMU のトピック (まだ出ていないトピックは、出たときに記録が始まる)."""
    path = workspace_device_file(get_package_prefix('mocube_bridge'))
    if not os.path.exists(path):
        return []
    registry = DeviceRegistry(path, timeout=0.0)
    registry.load()
    return [f'/mocube_{device.id}/imu/{name}'
            for device in registry.devices.values() for name in ('data_raw', 'data')]


def _executable(package, name):
    """実行ファイルのパス. ros2 run をはさむと、launch が止める合図が中のプロセスに届かない."""
    return os.path.join(get_package_prefix(package), 'lib', package, name)


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _ask_title(paths):
    """端末でタイトルを聞く. 端末でない・Ctrl+C・Ctrl+D なら空文字列."""
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        return ''
    print('\n' + '\n'.join(paths))
    previous = signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        return input('にタイトルをつけますか? (つけないなら空のまま Enter、残さないなら n): ')
    except (EOFError, KeyboardInterrupt):
        print()
        return ''
    finally:
        signal.signal(signal.SIGINT, previous)


def _wait_saved(name, videos, timeout=30.0):
    """
    記録を書き終わるまで待つ.

    launch が先に終わり、rosbag や動画をまだ書いていることがある。書いている途中だと名前を変えられず、消せない。
    name: 記録の名前に入っている日時。書いているプロセスの引数に入っているので、それが無くなるのを待つ。
    """
    deadline = time.monotonic() + timeout
    told = False
    while time.monotonic() < deadline:
        writing = subprocess.run(['pgrep', '-f', name], stdout=subprocess.DEVNULL).returncode == 0
        # カメラは映像を書き終わったあとに .csv を書く
        unfinished = any(path.endswith('.mkv') and os.path.exists(path)
                         and not os.path.exists(path[:-4] + '.csv') for path in videos)
        if not writing and not unfinished:
            return
        if not told:
            told = True
            print('記録を書き終わるのを待っています', flush=True)
        time.sleep(0.2)
    print('記録を書き終わったことを確かめられませんでした', flush=True)


def _start_archive(paths):
    """動画を圧縮して Drive に置く archive を、この端末が閉じても続くように裏で起動する."""
    videos = [path for path in paths if path.endswith('.mkv')]
    if not videos:
        return
    for video in videos:
        reserve(video)
    with open(ARCHIVE_LOG, 'a') as log:
        subprocess.Popen(['ros2', 'run', 'mocube_vision', 'archive'], stdin=subprocess.DEVNULL,
                         stdout=log, stderr=log, start_new_session=True)
    print(f'動画は裏で圧縮して Drive に置きます。経過: {ARCHIVE_LOG}')


def _name_at_exit(title, bag, device_manager, videos=(), archive=False):
    """
    終了時 (atexit)、launch が全部止まったあとで rosbag・動画・device_manager のログにタイトルをつける.

    bag: 記録した .mcap のパス (記録しないなら None)。分割されたときはディレクトリになっている。
    device_manager: device_manager の Node。pid からログファイルを探す。
    videos: 動画とその時刻の .csv のパス (撮れていないものは飛ばす)。
    """
    paths = []
    if bag is not None:
        _wait_saved(STAMP.search(os.path.basename(bag))[0], videos)
        for path in (bag, os.path.splitext(bag)[0]):
            if os.path.exists(path):
                paths.append(path)
                break
    paths += [path for path in videos if os.path.exists(path)]
    if device_manager.process_details:
        log = find_log_file(get_logging_directory(), device_manager.process_details['pid'])
        if log is not None:
            paths.append(log)
    if not paths:
        return
    if not title:
        title = _ask_title(paths)
    if wants_discard(title):
        for path in paths:
            try:
                discard(path)
            except OSError as e:
                print(f'消せませんでした: {e}')
                continue
            print(f'消しました: {path}')
        return
    named = []
    for path in paths:
        named.append(path)
        try:
            new_path = rename_with_title(path, title)
        except OSError as e:
            print(f'名前を変えられませんでした: {e}')
            continue
        if new_path is not None:
            print(new_path)
            named[-1] = new_path
    if archive:
        _start_archive(named)


def _setup(context, nodes):
    """device_manager・rosbag の記録・ほかのノード (nodes) を起動し、終了時の名前つけを予約する."""
    # device_manager はかならず起動する (別に ros2 run で起動していると UDP 5000 を取り合う)
    device_manager = Node(
        package='mocube_bridge', executable='device_manager', output='screen',
        parameters=[{'current_limit': int(LaunchConfiguration('current_limit').perform(context))}])
    actions = [device_manager]
    bag = None
    videos = []
    if _is_true(context, 'record'):
        bag_dir = os.path.abspath(os.path.expanduser(
            LaunchConfiguration('bag_dir').perform(context)))
        name = datetime.now().strftime('%Y%m%d_%H%M%S')
        bag = os.path.join(bag_dir, name + '.mcap')
        actions += [
            LogInfo(msg=f'rosbag に記録します: {bag}'),
            # 止めたあと .mcap を移すので、SIGTERM までの猶予を長めにとる
            ExecuteProcess(
                cmd=[_executable('mocube_sim', 'bag_recorder'), bag, *RECORD_TOPICS,
                     *_imu_topics()],
                output='screen', sigterm_timeout='20'),
        ]
        stem = os.path.join(LaunchConfiguration('video_dir').perform(context), name)
        if _is_true(context, 'video'):
            videos += [stem + '.mkv', stem + '.csv', stem + '.wav']
            actions.append(Node(
                package='mocube_vision', executable='camera', output='screen',
                sigterm_timeout='20', parameters=[{
                    'output': stem, 'measure': _is_true(context, 'measure'),
                    'audio': _is_true(context, 'audio')}]))
        if _is_true(context, 'screen'):
            videos += [stem + '_PC.mkv', stem + '_PC.csv']
            actions.append(ExecuteProcess(
                cmd=[_executable('mocube_vision', 'screen_recorder'), stem + '_PC.mkv'],
                output='screen', sigterm_timeout='20'))
    # ros2 launch のプロセスが終わるとき (全部のプロセスが止まったあと) に呼ばれる
    atexit.register(
        _name_at_exit, LaunchConfiguration('title').perform(context), bag, device_manager,
        videos, _is_true(context, 'archive'))
    return actions + nodes


def generate_launch_description():
    plan_file = LaunchConfiguration('plan_file')
    # 1 のように整数で渡しても float のパラメータになるようにする
    up_speed_ratio = ParameterValue(LaunchConfiguration('up_speed_ratio'), value_type=float)
    share = get_package_share_directory('mocube_sim')
    rviz_config = os.path.join(share, 'rviz', 'mocube_real.rviz')
    plotjuggler_layout = os.path.join(share, 'plotjuggler', 'mocube.xml')

    nodes = [
        Node(
            package='mocube_estimator', executable='state_estimator', output='screen',
            parameters=[{
                'initial_positions_file': LaunchConfiguration('initial_positions_file'),
                'speed_gain_mm': LaunchConfiguration('speed_gain_mm'),
                'origin_id': LaunchConfiguration('origin_id'),
                'up_speed_ratio': up_speed_ratio,
            }]),
        Node(
            package='mocube_executor', executable='move_server', output='screen',
            parameters=[{
                'up_speed_ratio': up_speed_ratio,
                'require_recording': ParameterValue(PythonExpression([
                    "'", LaunchConfiguration('record'), "'.lower() in ('true', '1') and '",
                    LaunchConfiguration('video'), "'.lower() in ('true', '1')"]), value_type=bool),
            }]),
        Node(
            package='mocube_sim', executable='estimate_viz', output='screen',
            parameters=[{
                'origin_id': LaunchConfiguration('origin_id'),
                'tilt': LaunchConfiguration('tilt'),
            }]),
        Node(
            package='mocube_sim', executable='rviz_window', arguments=[rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(
            package='mocube_sim', executable='log_overlay',
            condition=IfCondition(LaunchConfiguration('rviz'))),
        # レイアウトに受信の設定を足して開く (「Start Streaming?」に Yes で受信を始める)
        ExecuteProcess(
            cmd=['ros2', 'run', 'mocube_sim', 'plotjuggler_live', plotjuggler_layout],
            condition=IfCondition(LaunchConfiguration('plotjuggler'))),
        TimerAction(
            period=LaunchConfiguration('plan_delay'),
            actions=[Node(
                package='mocube_planner', executable='plan_executor', output='screen',
                parameters=[{'plan_file': plan_file}],
                condition=IfCondition(LaunchConfiguration('run_plan')))]),
    ]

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
            'speed_gain_mm', default_value='2.5705',
            description='state_estimator の速度係数 [mm/s/deg]'),
        DeclareLaunchArgument(
            'up_speed_ratio', default_value='0.855',
            description='上向きに動かすときの、本当の速さ / 指令どおりの速さ (1.0 なら補正しない)'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz を起動するか'),
        DeclareLaunchArgument(
            'origin_id', default_value=str(DEFAULT_ORIGIN_ID),
            description='原点に置いて固定するモジュールの ID (state_estimator などの origin_id)'),
        DeclareLaunchArgument(
            'tilt', default_value='false',
            description='RViz の立方体を IMU の傾きで傾けるか。'
                        '起動後も ros2 param set /estimate_viz tilt true / false で切り替えられる'),
        DeclareLaunchArgument(
            'current_limit', default_value='10',
            description='全サーボの電流制限 1..63 (1 ≒ 0.1 A)。0 ならファームの起動時の値のまま'),
        DeclareLaunchArgument(
            'plotjuggler', default_value='false', description='PlotJuggler を起動するか'),
        DeclareLaunchArgument(
            'record', default_value='false', description='rosbag に記録するか'),
        DeclareLaunchArgument(
            'bag_dir', default_value='~/.ros/mocube/bags',
            description='rosbag を置くディレクトリ。この直下に <日時>.mcap を置く'),
        DeclareLaunchArgument(
            'video', default_value='true',
            description='record:=true のとき、カメラも録画するか。録画の準備ができるまで手を始めない'),
        DeclareLaunchArgument(
            'measure', default_value='true',
            description='カメラの映像で位置をその場で測り、推定に使うか (video:=true のとき)'),
        DeclareLaunchArgument(
            'audio', default_value='true',
            description='カメラの録画に、カメラのマイクの音も入れるか'),
        DeclareLaunchArgument(
            'screen', default_value='true',
            description='record:=true のとき、Windows の全モニターも 1 本の動画に録画するか'),
        DeclareLaunchArgument(
            'archive', default_value='true',
            description='終了後に、動画を圧縮して Drive に置き、確かめてから元の映像を消すか'),
        DeclareLaunchArgument(
            'video_dir', default_value='/mnt/c/Users/obama/Videos/mocube',
            description='動画を置く Windows のフォルダ'),
        DeclareLaunchArgument(
            'title', default_value='',
            description='rosbag・動画・device_manager のログの名前につけるタイトル。空なら終了時に聞く'),

        OpaqueFunction(function=_setup, kwargs={'nodes': nodes}),
    ])
