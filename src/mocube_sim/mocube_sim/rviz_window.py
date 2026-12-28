"""
rviz_window: RViz を、前回のウィンドウの位置と大きさで開く.

  ros2 run mocube_sim rviz_window <設定.rviz>

RViz は設定ファイルの Window Geometry の X, Y, Width, Height の所に開く。開いている間のウィンドウの
位置と大きさを ~/.ros/mocube/rviz/<設定の名前>_window.json に覚えておき、次は、それを書き込んだ
設定の写し ~/.ros/mocube/rviz/<設定の名前>.rviz で開く。元の設定は変えない。
写しは起動のたびに作り直すので、RViz で保存した変更は残らない (残すなら元の設定に写す)。
覚えた位置に今モニターが無ければ、大きさだけを使う。xwininfo, xprop, xrandr が無ければ覚えない。
"""

import json
import os
import re
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_prefix
import yaml

STATE_DIR = os.path.expanduser('~/.ros/mocube/rviz')
KEYS = ('X', 'Y', 'Width', 'Height')
POLL_S = 1.0
# 設定の X, Y と xwininfo の位置の差 (WSLg の枠の分。測った値)。引かないと、開くたびに少しずつずれる
FRAME_OFFSET = (6, 27)


def _output(*command):
    """コマンドの標準出力を返す. 動かせない・失敗したら空文字列."""
    try:
        return subprocess.run(
            command, capture_output=True, text=True, errors='replace', timeout=5).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def parse_monitors(xrandr):
    """`xrandr --query` の出力 -> [(x, y, 幅, 高さ)]."""
    return [(int(x), int(y), int(w), int(h)) for w, h, x, y in
            re.findall(r' connected (?:primary )?(\d+)x(\d+)\+(\d+)\+(\d+)', xrandr)]


def parse_window(xwininfo):
    """`xwininfo -id` の出力 -> RViz の設定に書く {X, Y, Width, Height}. 最小化などで見えなければ None."""
    if 'Map State: IsViewable' not in xwininfo:
        return None
    values = {}
    for key, label in (('X', 'Absolute upper-left X'), ('Y', 'Absolute upper-left Y'),
                       ('Width', 'Width'), ('Height', 'Height')):
        found = re.search(rf'^\s*{label}:\s*(-?\d+)', xwininfo, re.MULTILINE)
        if found is None:
            return None
        values[key] = int(found.group(1))
    values['X'] -= FRAME_OFFSET[0]
    values['Y'] -= FRAME_OFFSET[1]
    return values


def on_screen(window, monitors):
    """ウィンドウの上端の中央がどれかのモニターの中にあるか (つかんで動かせるか)."""
    x, y = window['X'] + window['Width'] // 2, window['Y']
    return any(mx <= x < mx + w and my <= y < my + h for mx, my, w, h in monitors)


def with_geometry(config, window, monitors):
    """設定 (dict) の Window Geometry を window にした dict を返す. 画面の外なら大きさだけ."""
    keys = KEYS if on_screen(window, monitors) else ('Width', 'Height')
    geometry = {**(config.get('Window Geometry') or {}), **{k: window[k] for k in keys}}
    return {**config, 'Window Geometry': geometry}


def load_window(path):
    """覚えた位置と大きさ. 無い・壊れているなら None."""
    try:
        with open(path, encoding='utf-8') as f:
            window = json.load(f)
        return {k: int(window[k]) for k in KEYS}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_window(path, window):
    with open(path + '.tmp', 'w', encoding='utf-8') as f:
        json.dump(window, f)
    os.replace(path + '.tmp', path)


def find_window(pid):
    """プロセス pid の RViz の本体のウィンドウの ID. まだ無ければ None."""
    tree = _output('xwininfo', '-root', '-tree')
    for window_id in re.findall(r'(0x[0-9a-f]+) ".* - RViz"', tree):
        if re.search(rf'= {pid}$', _output('xprop', '-id', window_id, '_NET_WM_PID').strip()):
            return window_id
    return None


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if not argv:
        print('usage: rviz_window <設定.rviz>', file=sys.stderr)
        return 2
    name = os.path.splitext(os.path.basename(argv[0]))[0]
    state = os.path.join(STATE_DIR, name + '_window.json')
    copy = os.path.join(STATE_DIR, name + '.rviz')
    os.makedirs(STATE_DIR, exist_ok=True)

    with open(argv[0], encoding='utf-8') as f:
        config = yaml.safe_load(f)
    saved = load_window(state)
    if saved is not None:
        config = with_geometry(config, saved, parse_monitors(_output('xrandr', '--query')))
    with open(copy, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)

    # 端末の Ctrl+C が launch からのものと 2 重に届かないよう、別のセッションで動かして 1 回だけ伝える
    rviz = os.path.join(get_package_prefix('rviz2'), 'lib', 'rviz2', 'rviz2')
    proc = subprocess.Popen([rviz, '-d', copy, *argv[1:]], start_new_session=True)
    sent = set()

    def forward(signum, frame):
        if signum not in sent:
            sent.add(signum)
            proc.send_signal(signum)

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, forward)

    window_id = None
    while True:
        try:
            return proc.wait(timeout=POLL_S)
        except subprocess.TimeoutExpired:
            pass
        window_id = window_id or find_window(proc.pid)
        window = parse_window(_output('xwininfo', '-id', window_id)) if window_id else None
        if window is None or sent:
            continue
        if window != saved:
            save_window(state, window)
            saved = window


if __name__ == '__main__':
    sys.exit(main())
