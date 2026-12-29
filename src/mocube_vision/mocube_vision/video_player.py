"""
video_player: camera ノードで撮った動画を、rosbag の再生 (/clock) に合わせて映す.

  ros2 run mocube_vision video_player --ros-args -p use_sim_time:=true -p bag:=<rosbag.mcap>

動画は rosbag と同じ名前のもの (<名前>.mkv か .mp4 と、コマの時刻の <名前>.csv) を探す。
/clock の時刻のコマを出すので、一時停止や倍速でもずれない。replay.launch.py が起動する。
measure:=true なら、本番と同じように位置を測って /vision/positions に出す。
"""

import bisect
import csv
import glob
import os
import sys

import cv2
from mocube_vision.vision_node import VisionPublisher

FOLDERS = ['/mnt/c/Users/*/Videos/mocube', '/mnt/g/*/09_写真_動画/mocube(ラッピニ)']
TITLE = 'mocube replay'


def find_video(bag, folders=None):
    """Rosbag と同じ名前の動画を探す. 時刻の .csv が横にあるものだけ. 無ければ None."""
    name = os.path.splitext(os.path.basename(bag.rstrip('/')))[0]
    for pattern in folders or FOLDERS:
        for folder in sorted(glob.glob(pattern)):
            for extension in ('.mkv', '.mp4'):
                path = os.path.join(folder, name + extension)
                if os.path.exists(path) and os.path.exists(os.path.join(folder, name + '.csv')):
                    return path
    return None


def read_stamps(video):
    with open(os.path.splitext(video)[0] + '.csv', encoding='utf-8') as f:
        return [float(row['unix_time']) for row in csv.DictReader(f)]


class VideoReader:
    """時刻を渡すと、その時刻に見えていたコマを返す."""

    def __init__(self, video):
        self.stamps = read_stamps(video)
        self._path = video
        self._open()

    def _open(self):
        self._capture = cv2.VideoCapture(self._path)
        if not self._capture.isOpened():
            raise OSError(f'動画を開けません: {self._path}')
        self.index = -1

    def at(self, t):
        """時刻 t のコマ. 前に返したものと同じか、動画の範囲の外なら None."""
        target = bisect.bisect_right(self.stamps, t) - 1
        if target < 0 or target == self.index or t > self.stamps[-1] + 0.5:
            return None
        if target < self.index:
            self._open()  # 前に戻った
        # コマの番号と .csv の行がずれないよう、飛ばすときも 1 コマずつ進める
        while self.index < target:
            if not self._capture.grab():
                return None
            self.index += 1
        return self._capture.retrieve()[1]


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    rclpy.init(args=args)
    node = Node('video_player')
    bag = os.path.expanduser(node.declare_parameter('bag', '').value)
    video = node.declare_parameter('video', '').value or find_video(bag)
    width = node.declare_parameter('width', 1280).value
    if not video:
        node.get_logger().warning(f'同じ名前の動画がないので、映像は出しません: {bag}')
        return 0
    vision = VisionPublisher(node) if node.declare_parameter('measure', False).value else None
    rotate = node.declare_parameter('rotate180', False).value
    reader = VideoReader(video)
    node.get_logger().info(f'動画: {video}')
    shown = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            t = node.get_clock().now().nanoseconds * 1e-9
            image = reader.at(t)
            if image is not None:
                if rotate:
                    image = cv2.rotate(image, cv2.ROTATE_180)
                source = image.shape[1]
                if vision:
                    vision.put(reader.stamps[reader.index], image)
                height = width * image.shape[0] // image.shape[1]
                image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
                if vision:
                    vision.tracker.draw(image, width / source)
                text = f'{t - reader.stamps[0]:.1f} s'
                for ink, thick in (((0, 0, 0), 5), ((255, 255, 255), 2)):
                    cv2.putText(image, text, (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.1, ink, thick,
                                cv2.LINE_AA)
                if not shown:
                    cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                    cv2.resizeWindow(TITLE, width, height)
                cv2.imshow(TITLE, image)
                shown += 1
            if shown:
                cv2.waitKey(1)
                if cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if vision:
        vision.close()
    print(f'{shown} コマ映しました' + (f'、{vision.measured} コマ測りました' if vision else ''), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
