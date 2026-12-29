"""
camera: Windows につないだ USB カメラの映像を、WSL から取り込んで保存する.

  ros2 run mocube_vision camera --ros-args -p title:=試験の名前
  ros2 run mocube_vision camera --ros-args -p record:=false          # 見るだけ (保存しない)

Windows の ffmpeg.exe を WSL から起動し、カメラの JPEG をそのまま (画質を落とさず) 受け取る。
保存先 (Windows のフォルダ) に次の 3 つを置く。
  <title>_<日時>.mkv  カメラの映像 (音は入っていない)
  <title>_<日時>.csv  各コマが WSL に届いた時刻 (rosbag と同じ時計の UNIX 時刻 [s])
  <title>_<日時>.wav  カメラのマイクの音。頭は最初のコマにそろえてある (audio:=false で録らない)
archive が圧縮するときに、音を映像に合わせて 1 本にする。
映像の中の時刻は Windows の時計で、WSL と数 % ずれることがある。測るときは .csv の時刻を使う
(track_video は、動画と同じ名前の .csv があれば自動で使う)。
/camera/image/compressed には、縮めた映像を preview_hz で出す。元の大きさでは流さない
(4K は毎秒 20 MB ほどあり、制御の通信の邪魔になるため)。
ウィンドウに今の映像を映す (view:=false で出さない)。止めるときは Ctrl+C か、ウィンドウで q。
ウィンドウを × で閉じたときは、映すのだけをやめて保存は続ける。

measure:=true なら、映ったモジュールの位置をその場で測って /vision/positions に出し、ウィンドウに枠と
進み [マス]・傾き [deg] を重ねる (live_tracker.py)。推定の並び (/module_states) が決まると始まる。

real.launch.py record:=true は、保存先を output:=<拡張子なしのパス> で渡して起動する。
最初のコマから ready_after 秒たつまで /recording/ready に false、そのあと true を 0.5 秒ごとに出す
(コマが来なくなれば出なくなる)。move_server はこれが true の間だけ手を始める。
"""

import csv
import datetime
import os
import re
import signal
import subprocess
import sys
import threading
import time

import cv2
from mocube_vision.microphone import find_microphone, Microphone
from mocube_vision.vision_node import VisionPublisher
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


class Viewer:
    """
    いちばん新しいコマだけをウィンドウに映す.

    取り込みは別のスレッドで動かし、間に合わないコマは飛ばすので、保存と取り込みを待たせない。
    ウィンドウの処理 (run) はメインのスレッドで呼ぶ。
    """

    TITLE = 'mocube camera'

    def __init__(self, recording, width=1280, tracker=None):
        self._tracker = tracker
        self.shown = 0
        self._recording = recording
        self._width = width
        self._source_width = None
        self._latest = None
        self._new = threading.Condition()

    def show(self, data, elapsed, rate, wait=False):
        with self._new:
            self._latest = (data, elapsed, rate, wait)
            self._new.notify()

    def run(self, finished):
        """取り込みが終わる (finished) か、ウィンドウが閉じられるまで映す. q が押されたら True."""
        opened = False
        quit_requested = False
        while not finished():
            with self._new:
                self._new.wait_for(lambda: self._latest, timeout=0.05)
                latest, self._latest = self._latest, None
            if latest:
                image = decode_small(latest[0], self._width)
                if image is None:
                    continue
                if not opened:
                    cv2.namedWindow(self.TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                    height = self._width * image.shape[0] // image.shape[1]
                    cv2.resizeWindow(self.TITLE, self._width, height)
                    opened = True
                if self._tracker:
                    self._tracker.draw(image, image.shape[1] / self._full_width(latest[0]))
                draw_status(image, self._recording, *latest[1:])
                cv2.imshow(self.TITLE, image)
                self.shown += 1
            if opened:
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    quit_requested = True
                    break
                if cv2.getWindowProperty(self.TITLE, cv2.WND_PROP_VISIBLE) < 1:
                    break
        if opened:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
        return quit_requested

    def _full_width(self, data):
        if self._source_width is None:
            header = np.frombuffer(data, np.uint8)
            self._source_width = cv2.imdecode(header, cv2.IMREAD_REDUCED_GRAYSCALE_8).shape[1] * 8
        return self._source_width


def decode_small(data, width):
    """JPEG を、幅が width を下回らない範囲で縮めて復号する (縮めるほど速い)."""
    data = np.frombuffer(data, np.uint8)
    image = cv2.imdecode(data, cv2.IMREAD_REDUCED_COLOR_2)
    if image is not None and image.shape[1] < width:
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
    return image


def draw_status(image, recording, elapsed, rate, wait=False):
    """左上に、保存中かどうかと、始めの待ち時間 (WAIT) かどうかと、経過時間、1 秒あたりのコマ数を書く."""
    state = ('REC' if recording else 'LIVE') + (' WAIT' if wait else '')
    text = f'{state} {int(elapsed) // 60:02d}:{int(elapsed) % 60:02d}'
    text += f'  {rate:.0f} fps'
    scale = image.shape[1] / 1280
    place = (int(20 * scale), int(45 * scale))
    color = (60, 60, 255) if recording else (255, 255, 255)
    for ink, thick in (((0, 0, 0), 5), (color, 2)):
        cv2.putText(image, text, place, cv2.FONT_HERSHEY_SIMPLEX, 1.1 * scale, ink,
                    max(1, int(thick * scale)), cv2.LINE_AA)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import Bool
    # ros2 launch では Ctrl+C が 2 重に届く。2 回目で保存の途中に止まらないよう、自分で受ける
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    interrupted = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, lambda *_: interrupted.set())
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
    output = param('output', '')
    ready_after = param('ready_after', 3.0)
    preview_hz = param('preview_hz', 5.0)
    view = param('view', True)
    measure = param('measure', False)
    audio = param('audio', True)
    microphone_text = param('microphone', 'Spedal 4K')
    log = node.get_logger()
    if not os.path.exists(ffmpeg):
        log.error(f'{ffmpeg} がありません。README の「カメラ」のとおりに置いてください')
        return 1
    try:
        listing = list_devices(ffmpeg)
        name = find_camera(listing, text)
        video = microphone = None
        if record:
            title = f'{re.sub(r"[^0-9A-Za-z_ぁ-んァ-ヶー一-龠-]", "_", title)}_'
            title += f'{datetime.datetime.now():%Y%m%d_%H%M%S}'
            stem = output or os.path.join(folder, title)
            video = windows_path(stem + '.mkv')
            os.makedirs(os.path.dirname(stem), exist_ok=True)
            if audio:
                found = find_microphone(listing, microphone_text)
                if found:
                    microphone = Microphone(ffmpeg, found)
                else:
                    log.warning(f'マイク "{microphone_text}" が見つからないので、音なしで録ります')
    except (LookupError, ValueError) as e:
        log.error(str(e))
        return 1

    publisher = node.create_publisher(CompressedImage, '/camera/image/compressed', 1)
    ready_publisher = node.create_publisher(Bool, '/recording/ready', 1)
    # 端末の Ctrl+C が ffmpeg に直接届かないように分け、'q' を送って書き終わらせる
    process = subprocess.Popen(
        capture_command(ffmpeg, name, size, fps, video), stdin=subprocess.PIPE,
        stdout=subprocess.PIPE, cwd='/mnt/c', start_new_session=True)
    vision = VisionPublisher(node) if measure else None
    if vision:
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    viewer = None
    if view and (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        viewer = Viewer(recording=bool(video), tracker=vision and vision.tracker)
    elif view:
        log.warning('画面が無いので、ウィンドウは出しません')
    times = []
    steady_times = []  # 飛ばない時計での時刻。コマの間隔や経過時間はこちらで測る
    stop, finished = threading.Event(), threading.Event()

    def publish_preview(data, now):
        small = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_REDUCED_COLOR_4)
        if small is None:
            return
        message = CompressedImage()
        message.header.stamp.sec = int(now)
        message.header.stamp.nanosec = int(now % 1 * 1e9)
        message.header.frame_id = 'camera'
        message.format = 'jpeg'
        message.data = cv2.imencode('.jpg', small)[1].tobytes()
        publisher.publish(message)

    def capture():
        next_preview = next_ready = 0.0
        asked = False
        try:
            for data in read_jpegs(process.stdout):
                now, steady = time.time(), time.monotonic()
                times.append(now)
                steady_times.append(steady)
                if stop.is_set():
                    # 止まるまでに届いた分も読む (読まないと ffmpeg が書き込みで止まる)
                    if not asked:
                        asked = True
                        process.stdin.write(b'q')
                        process.stdin.close()
                    continue
                if len(times) == 1:
                    log.info(f'"{name.strip()}" {size} の取り込みを始めました'
                             + (f'。保存先: {video}' if video else ' (保存なし)')
                             + ('。音も録ります' if microphone else ''))
                if vision:
                    vision.put(now, data, steady)
                ready = steady - steady_times[0] >= ready_after
                if video and steady >= next_ready:
                    next_ready = steady + 0.5
                    ready_publisher.publish(Bool(data=ready))
                if viewer:
                    recent = steady_times[-25:]
                    rate = (len(recent) - 1) / max(recent[-1] - recent[0], 1e-3)
                    viewer.show(data, steady - steady_times[0], rate, bool(video) and not ready)
                if preview_hz > 0 and steady >= next_preview:
                    next_preview = steady + 1.0 / preview_hz
                    publish_preview(data, now)
        finally:
            finished.set()

    thread = threading.Thread(target=capture, daemon=True)
    thread.start()
    stopped_by_user = False
    if viewer:
        try:
            stopped_by_user = viewer.run(lambda: finished.is_set() or interrupted.is_set())
        except cv2.error as e:
            log.error(f'ウィンドウを出せませんでした。取り込みは続けます: {e}')
    while not (stopped_by_user or interrupted.is_set() or finished.wait(0.2)):
        pass
    stopped_by_user = stopped_by_user or interrupted.is_set()
    stop.set()
    thread.join(timeout=10.0)
    if vision:
        vision.close()
    if thread.is_alive():
        process.kill()  # カメラが止まって 1 コマも来ないとき
        thread.join()
    process.wait()
    if microphone and not times:
        microphone.close()
    elif microphone and not microphone.save(stem + '.wav', steady_times[0], steady_times[-1]):
        log.warning('マイクから音が来ませんでした。映像だけ残します')
    if video and times:
        with open(stem + '.csv', 'w', encoding='utf-8', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['frame', 'unix_time'])
            writer.writerows([i, f'{t:.4f}'] for i, t in enumerate(times))
    rate = (len(times) - 1) / (steady_times[-1] - steady_times[0]) if len(times) > 1 else 0.0
    print(f'{len(times)} コマ、平均 {rate:.1f} fps' + (f': {video}' if video and times else '')
          + (f' (映したのは {viewer.shown} コマ)' if viewer else '')
          + (f' (測れたのは {vision.measured} コマ)' if vision else ''))
    if not times:
        print('映像が来ませんでした。ほかのアプリがカメラを使っていないか確かめてください',
              file=sys.stderr)
    elif not stopped_by_user:
        print('映像が途中で止まりました。カメラの接続を確かめてください', file=sys.stderr)
    return 0 if times and stopped_by_user else 1


if __name__ == '__main__':
    sys.exit(main())
