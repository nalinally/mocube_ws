"""
screen_recorder: Windows の画面全体を録画する.

  ros2 run mocube_vision screen_recorder <出力.mkv>       # Ctrl+C で止める

real.launch.py record:=true が起動する。音は録らない。録画の始まりの時刻 (rosbag と同じ時計) を
<出力>.csv に、1 秒ごとの「UNIX 時刻, 録画の中の時刻 [s]」として書く。
"""

import csv
import os
import signal
import subprocess
import sys
import time

from mocube_vision.camera import FFMPEG, QUIET, windows_path


def command(ffmpeg, output, monitor=0, fps=30):
    source = f'ddagrab=output_idx={monitor}:framerate={fps},hwdownload,format=bgra,format=nv12'
    return [ffmpeg, *QUIET, '-f', 'lavfi', '-i', source, '-c:v', 'h264_qsv',
            '-global_quality', '26', '-n', output, '-progress', 'pipe:1', '-stats_period', '1']


def progress_seconds(line):
    """Ffmpeg の -progress の行が録画の長さなら秒で返す. ほかの行なら None."""
    key, _, value = line.strip().partition('=')
    if key != 'out_time_us' or not value.lstrip('-').isdigit():
        return None
    return int(value) / 1e6


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if len(argv) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    if not os.path.exists(FFMPEG):
        print(f'{FFMPEG} がありません', file=sys.stderr)
        return 1
    video = windows_path(os.path.abspath(argv[0]))
    os.makedirs(os.path.dirname(os.path.abspath(argv[0])), exist_ok=True)
    process = subprocess.Popen(
        command(FFMPEG, video), stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
        cwd='/mnt/c', start_new_session=True)
    stopping = False

    def stop(*_):
        nonlocal stopping
        if not stopping:
            stopping = True
            try:
                process.stdin.write('q')
                process.stdin.flush()
            except OSError:
                pass  # もう終わっている
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, stop)

    with open(os.path.splitext(argv[0])[0] + '.csv', 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['unix_time', 'video_time'])
        for line in process.stdout:
            seconds = progress_seconds(line)
            if seconds is not None and seconds > 0:
                writer.writerow([f'{time.time():.3f}', f'{seconds:.3f}'])
                f.flush()
    code = process.wait()
    if code != 0 or not stopping:
        print('画面録画が途中で止まりました', file=sys.stderr)
        return 1
    print(f'画面録画: {video}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
