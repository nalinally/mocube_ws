from datetime import datetime

from mocube_sim.log_overlay import format_line, is_ignored, overlay_html
from rcl_interfaces.msg import Log


def make_log(level, name, text, t=datetime(2026, 12, 16, 17, 0, 1, 234000)):
    msg = Log()
    msg.level = level
    msg.name = name
    msg.msg = text
    stamp = t.timestamp()
    msg.stamp.sec = int(stamp)
    msg.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    return msg


def test_format_line():
    line = format_line(make_log(Log.INFO, 'timed_return_test', 'ID1 サーボ5: 1.0 秒正回転'))
    assert line == ('<span style="color: #f0f0f0">'
                    '17:00:01.234 I timed_return_test: ID1 サーボ5: 1.0 秒正回転</span>')


def test_format_line_escapes_html_and_newlines():
    line = format_line(make_log(Log.ERROR, 'a', '<x> & y\nz'))
    assert '#ff5252' in line
    assert 'E a: &lt;x&gt; &amp; y<br>z' in line


def test_is_ignored():
    ignore = ['rviz2', 'log_overlay']
    assert is_ignored('rviz2', ignore)
    assert is_ignored('rviz2.render', ignore)
    assert not is_ignored('rviz2x', ignore)
    assert not is_ignored('device_manager', ignore)


def test_overlay_html():
    assert overlay_html(['a', 'b']) == 'a<br>b'
