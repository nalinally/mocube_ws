"""
log_overlay: /rosout のテキストログを、RViz の 3D 画面の左下に重ねて表示する.

  ros2 run mocube_sim log_overlay
  ros2 run mocube_sim log_overlay --ros-args -p lines:=20 -p min_level:=30   # 警告以上だけ 20 行

/rosout (どのノードの get_logger() の出力も流れる) を受け、新しい順に lines 行を
rviz_2d_overlay_msgs/OverlayText にして log/overlay に出す。RViz の
rviz_2d_overlay_plugins/TextOverlay ディスプレイで見る (mocube_real.rviz に入っている)。
RViz 標準の Marker の文字は ASCII しか描けず日本語が出ないので、Qt で描くこのプラグインを使う。

時刻はログを出した時刻 (/rosout の stamp)。rosbag の再生でも記録したときの時刻が出る。
real.launch.py と replay.launch.py が起動する。

パラメータ:
  lines (int, 12): 表示する行数
  min_level (int, 20): これより低いレベルは出さない (10 DEBUG, 20 INFO, 30 WARN, 40 ERROR, 50 FATAL)
  ignore_nodes (string[]): 出さないノード (ロガー名)。RViz・再生・このノード自身など
  text_size (double, 11.0): 文字の大きさ [pt]
  width (int, 1000): 表示の幅 [px] (はみ出す行は折り返す)
"""

from datetime import datetime
import html

from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rviz_2d_overlay_msgs.msg import OverlayText
from std_msgs.msg import ColorRGBA

# レベル -> (表示する 1 文字, 色)
LEVELS = {
    Log.DEBUG: ('D', '#9e9e9e'),
    Log.INFO: ('I', '#f0f0f0'),
    Log.WARN: ('W', '#ffd54f'),
    Log.ERROR: ('E', '#ff5252'),
    Log.FATAL: ('F', '#ff5252'),
}

DEFAULT_IGNORE = [
    'rviz2', 'rviz', 'log_overlay', 'rosbag2_player', 'rosbag2_recorder', 'plotjuggler',
]


def is_ignored(name, ignore):
    """ロガー名 name が ignore のどれか (またはその子 '<名前>.xxx') か."""
    return any(name == n or name.startswith(n + '.') for n in ignore)


def format_line(msg):
    """Log 1 件を、表示する 1 行 (HTML) にする. 例: '17:00:01.234 I timed_return_test: ...'."""
    letter, color = LEVELS.get(msg.level, ('?', '#f0f0f0'))
    t = datetime.fromtimestamp(msg.stamp.sec + msg.stamp.nanosec * 1e-9)
    text = html.escape(f'{t:%H:%M:%S}.{t.microsecond // 1000:03d} {letter} {msg.name}: {msg.msg}')
    text = text.replace('\n', '<br>')
    return f'<span style="color: {color}">{text}</span>'


def overlay_html(lines):
    """古い順の行を、表示する HTML にする (新しいものが下)."""
    return '<br>'.join(lines)


class LogOverlay(Node):

    def __init__(self):
        super().__init__('log_overlay')
        self._lines_max = self.declare_parameter('lines', 12).value
        self._min_level = self.declare_parameter('min_level', int(Log.INFO)).value
        self._ignore = list(self.declare_parameter('ignore_nodes', DEFAULT_IGNORE).value)
        self._text_size = float(self.declare_parameter('text_size', 11.0).value)
        self._width = self.declare_parameter('width', 1000).value
        self._lines = []

        # 後からつないだ RViz にも最後の表示が出るよう transient local で出す
        self._publisher = self.create_publisher(
            OverlayText, 'log/overlay',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # volatile で受ける (各ノードが溜めている過去のログまでは取りに行かない)
        self.create_subscription(
            Log, '/rosout', self._on_log,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self._publish()

    def _on_log(self, msg):
        if msg.level < self._min_level or is_ignored(msg.name, self._ignore):
            return
        self._lines.append(format_line(msg))
        del self._lines[:-self._lines_max]
        self._publish()

    def _publish(self):
        msg = OverlayText()
        msg.action = OverlayText.ADD
        msg.width = int(self._width)
        msg.height = int(self._lines_max * self._text_size * 1.4) + 10
        msg.horizontal_alignment = OverlayText.LEFT
        msg.vertical_alignment = OverlayText.BOTTOM
        msg.horizontal_distance = 10
        msg.vertical_distance = 10
        msg.bg_color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.55)
        msg.fg_color = ColorRGBA(r=0.94, g=0.94, b=0.94, a=1.0)
        msg.line_width = 1
        msg.text_size = self._text_size
        msg.font = 'IPAexGothic'
        msg.text = overlay_html(self._lines) if self._lines else '(ログ待ち)'
        self._publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LogOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
