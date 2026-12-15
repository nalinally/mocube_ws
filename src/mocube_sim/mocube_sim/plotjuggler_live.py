"""
plotjuggler_live: mocube_sim の PlotJuggler レイアウトで、ライブの topic を見る.

  ros2 run mocube_sim plotjuggler_live            # レイアウトは share/mocube_sim/plotjuggler/mocube.xml
  ros2 run mocube_sim plotjuggler_live <レイアウト.xml>

PlotJuggler 3.17 は、レイアウトを開いた時点でまだ無い系列 (受信を始める前のライブの topic) を
警告 1 回だけでグラフから消してしまう。レイアウトに <previouslyLoaded_Streamer> があると、
「Start Streaming?」に Yes で、グラフを読む前に系列を空で作ってから ROS2 Topic Subscriber を始める。
そこで、それを足したレイアウトを ~/.ros/mocube/plotjuggler_live.xml に書き出して PlotJuggler を開く。
元のレイアウト (再生でも使う) は変えない。
"""

import os
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

STREAMER = 'ROS2 Topic Subscriber'
LIVE_LAYOUT = os.path.expanduser('~/.ros/mocube/plotjuggler_live.xml')


def with_streamer(layout_xml, streamer=STREAMER):
    """レイアウトの XML に <previouslyLoaded_Streamer name=streamer> を入れた XML を返す (あれば置き換える)."""
    root = ET.fromstring(layout_xml)
    for old in root.findall('previouslyLoaded_Streamer'):
        root.remove(old)
    ET.SubElement(root, 'previouslyLoaded_Streamer', name=streamer)
    return ET.tostring(root, encoding='unicode')


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if argv:
        layout = argv[0]
    else:
        layout = os.path.join(
            get_package_share_directory('mocube_sim'), 'plotjuggler', 'mocube.xml')
    with open(layout, encoding='utf-8') as f:
        live = with_streamer(f.read())
    os.makedirs(os.path.dirname(LIVE_LAYOUT), exist_ok=True)
    with open(LIVE_LAYOUT, 'w', encoding='utf-8') as f:
        f.write(live)
    # --start_streamer は Streaming の一覧で選ぶだけ (表示名で探す)
    command = ['ros2', 'run', 'plotjuggler', 'plotjuggler',
               '-n', '-l', LIVE_LAYOUT, '--start_streamer', STREAMER]
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
