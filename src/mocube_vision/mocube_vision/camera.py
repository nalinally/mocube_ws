"""
camera: Windows につないだ USB カメラの映像を、WSL から取り込んで保存する.

  ros2 run mocube_vision camera --ros-args -p title:=試験の名前
  ros2 run mocube_vision camera --ros-args -p record:=false          # 確認用の映像を流すだけ

Windows の ffmpeg.exe を WSL から起動し、カメラの JPEG をそのまま (画質を落とさず) 受け取る。
保存先 (Windows のフォルダ) に次の 2 つを置く。
  <title>_<日時>.mkv  カメラの映像
  <title>_<日時>.csv  各コマが WSL に届いた時刻 (rosbag と同じ時計の UNIX 時刻 [s])
映像の中の時刻は Windows の時計で、WSL と数 % ずれることがある。測るときは .csv の時刻を使う
(track_video は、動画と同じ名前の .csv があれば自動で使う)。
/camera/image/compressed には、縮めた映像を preview_hz で出す。元の大きさでは流さない
(4K は毎秒 20 MB ほどあり、制御の通信の邪魔になるため)。止めるときは Ctrl+C。
"""

import csv
import datetime
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np

HOME = '/mnt/c/Users/obama'
FFMPEG = HOME + '/AppData/Local/mocube/ffmpeg.exe'
QUIET = ['-hide_banner', '-loglevel', 'error']


def windows_path(path):
    """'/mnt/c/a/b' -> 'C:/a/b'."""
    found = re.fullmatch(r'/mnt/([a-z])/(.*)', path)
    if not found:
        raise ValueError(f'保存先は /mnt/c/ などの Windows のフォルダにしてください: {path}')
    return f'{found[1].upper()}:/{found[2]}'


def find_camera(listing, text):
    """Ffmpeg のデバイス一覧から、名前に text を含むカメラの正式な名前 (末尾の空白も含む) を返す."""
    names = re.findall(r'"([^"]*)" \(video\)', listing)
    for name in names:
        if text.lower() in name.lower():
            return name
    raise LookupError(f'カメラ "{text}" が見つかりません。見えているカメラ: {names}')


def list_devices(ffmpeg):
    result = subprocess.run(
        [ffmpeg, '-hide_banner', '-f', 'dshow', '-list_devices', 'true', '-i', 'dummy'],
        capture_output=True, stdin=subprocess.DEVNULL, cwd='/mnt/c', timeout=20)
    return result.stderr.decode('utf-8', 'replace')


def read_jpegs(stream):
    """Ffmpeg の mpjpeg の出力から、JPEG を 1 枚ずつ返す."""
    while True:
        line = stream.readline()
        if not line:
            return
        if line.lower().startswith(b'content-length:'):
            size = int(line.split(b':')[1])
            stream.readline()
            data = stream.read(size)
            if len(data) < size:
                return
            yield data


def capture_command(ffmpeg, name, size, fps, output=None):
    # 時計の時刻を書かせる。書かせないと、実際のコマ数によらず fps どおりの間隔になる
    command = [ffmpeg, *QUIET, '-use_wallclock_as_timestamps', '1', '-f', 'dshow',
               '-rtbufsize', '256M', '-vcodec', 'mjpeg', '-video_size', size,
               '-framerate', str(fps), '-i', f'video={name}']
    if output:
        command += ['-map', '0:v', '-c', 'copy', '-n', output]
    return command + ['-map', '0:v', '-c', 'copy', '-f', 'mpjpeg', 'pipe:1']


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CompressedImage
    rclpy.init(args=args)
    node = Node('camera')

    def param(name, default):
        return node.declare_parameter(name, default).value
    ffmpeg = param('ffmpeg', FFMPEG)
    text = param('camera', 'Spedal 4K')
    size = param('size', '3840x2160')
    fps = param('fps', 30)
    title = param('title', 'camera')
    folder = param('folder', HOME + '/Videos/mocube')
    record = param('record', True)
    preview_hz = param('preview_hz', 5.0)
    log = node.get_logger()
    if not os.path.exists(ffmpeg):
        log.error(f'{ffmpeg} がありません。README の「カメラ」のとおりに置いてください')
        return 1
    try:
        name = find_camera(list_devices(ffmpeg), text)
        video = None
        if record:
            stem = f'{re.sub(r"[^0-9A-Za-z_ぁ-んァ-ヶー一-龠-]", "_", title)}_'
            stem = os.path.join(folder, stem + f'{datetime.datetime.now():%Y%m%d_%H%M%S}')
            video = windows_path(stem + '.mkv')
            os.makedirs(folder, exist_ok=True)
    except (LookupError, ValueError) as e:
        log.error(str(e))
        return 1

    publisher = node.create_publisher(CompressedImage, '/camera/image/compressed', 1)
    # 端末の Ctrl+C が ffmpeg に直接届かないように分け、'q' を送って書き終わらせる
    process = subprocess.Popen(
        capture_command(ffmpeg, name, size, fps, video), stdin=subprocess.PIPE,
        stdout=subprocess.PIPE, cwd='/mnt/c', start_new_session=True)
    times = []
    next_preview = 0.0
    stopped_by_user = False
    try:
        for data in read_jpegs(process.stdout):
            now = time.time()
            times.append(now)
            if len(times) == 1:
                log.info(f'"{name.strip()}" {size} の取り込みを始めました'
                         + (f'。保存先: {video}' if video else ' (保存なし)'))
            if not rclpy.ok():
                break
            if preview_hz > 0 and now >= next_preview:
                next_preview = now + 1.0 / preview_hz
                small = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_REDUCED_COLOR_4)
                if small is not None:
                    message = CompressedImage()
                    message.header.stamp.sec = int(now)
                    message.header.stamp.nanosec = int(now % 1 * 1e9)
                    message.header.frame_id = 'camera'
                    message.format = 'jpeg'
                    message.data = cv2.imencode('.jpg', small)[1].tobytes()
                    publisher.publish(message)
    except KeyboardInterrupt:
        stopped_by_user = True
    stopped_by_user = stopped_by_user or not rclpy.ok()
    try:
        process.stdin.write(b'q')
        process.stdin.close()
    except OSError:
        pass
    # 止まるまでに届いた分も読む (読まないと ffmpeg が書き込みで止まる)
    times += [time.time() for _ in read_jpegs(process.stdout)]
    process.wait()
    if video and times:
        with open(stem + '.csv', 'w', encoding='utf-8', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['frame', 'unix_time'])
            writer.writerows([i, f'{t:.4f}'] for i, t in enumerate(times))
    rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
    print(f'{len(times)} コマ、平均 {rate:.1f} fps' + (f': {video}' if video and times else ''))
    if not times:
        print('映像が来ませんでした。ほかのアプリがカメラを使っていないか確かめてください',
              file=sys.stderr)
    elif not stopped_by_user:
        print('映像が途中で止まりました。カメラの接続を確かめてください', file=sys.stderr)
    return 0 if times and stopped_by_user else 1


if __name__ == '__main__':
    sys.exit(main())
