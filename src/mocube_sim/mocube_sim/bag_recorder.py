"""
bag_recorder: ros2 bag record で記録し、終わったら .mcap を 1 ファイルにして置く.

ros2 bag record はかならずディレクトリ (<名前>/<名前>_0.mcap と metadata.yaml) を作る。
それだと開くのに 1 段もぐる必要があるので、隠しディレクトリ .<名前>.recording/ に記録し、
止まったら <出力>.mcap に移してディレクトリを消す。.mcap だけで ros2 bag play・info、
PlotJuggler で開ける。

  ros2 run mocube_sim bag_recorder ~/.ros/mocube/bags/電流_20261215_170000.mcap /modules /tf

real.launch.py が起動する。Ctrl+C (SIGINT)・SIGTERM・SIGHUP は 1 回だけ ros2 bag record に伝え、
書き終わるのを待つ。ros2 bag record は別のプロセスグループで動かすので、端末の Ctrl+C が
直接 2 重に届くことはない。
"""

import os
import shutil
import signal
import subprocess
import sys


def recording_dir(output):
    """'.../20261215_170000.mcap' -> '.../.20261215_170000.recording'."""
    directory, name = os.path.split(output)
    stem = os.path.splitext(name)[0]
    return os.path.join(directory, f'.{stem}.recording')


def unique_path(path):
    """既にあれば '<stem>_2.mcap', '<stem>_3.mcap', ... の空いているものを返す."""
    if not os.path.exists(path):
        return path
    stem, ext = os.path.splitext(path)
    n = 2
    while os.path.exists(f'{stem}_{n}{ext}'):
        n += 1
    return f'{stem}_{n}{ext}'


def finalize(record_dir, output):
    """
    記録したディレクトリの .mcap を output に移し、ディレクトリを消す. 置いたパスを返す.

    .mcap が無ければ None (ディレクトリはそのまま)。分割されて 2 つ以上あれば、
    ディレクトリのまま <output から .mcap を除いた名前>/ にして、そのパスを返す。
    """
    # ros2 bag record のファイル名は <ディレクトリ名>_0.mcap で '.' から始まるので glob では拾えない
    files = sorted(os.path.join(record_dir, f)
                   for f in os.listdir(record_dir) if f.endswith('.mcap'))
    if not files:
        return None
    if len(files) > 1:
        target = unique_path(os.path.splitext(output)[0])
        os.rename(record_dir, target)
        return target
    target = unique_path(output)
    os.rename(files[0], target)
    shutil.rmtree(record_dir)
    return target


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) < 2:
        print('usage: bag_recorder <出力.mcap> <トピック>...', file=sys.stderr)
        return 2
    output = os.path.abspath(os.path.expanduser(argv[0]))
    topics = argv[1:]
    record_dir = recording_dir(output)
    os.makedirs(os.path.dirname(output), exist_ok=True)
    if os.path.exists(record_dir):
        shutil.rmtree(record_dir)  # 前回の失敗の残り (ros2 bag record は既存を拒む)

    proc = subprocess.Popen(
        ['ros2', 'bag', 'record', '-s', 'mcap', '-o', record_dir, '--topics', *topics],
        start_new_session=True)

    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        if not stopping:
            stopping = True
            proc.send_signal(signal.SIGINT)

    # SIGHUP (端末や tmux を閉じた) も止める。別のセッションの ros2 bag record には届かないので
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, stop)
    returncode = proc.wait()

    target = finalize(record_dir, output)
    if target is None:
        print(f'rosbag が記録されていません: {record_dir}', file=sys.stderr)
        return returncode or 1
    print(f'rosbag: {target}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
