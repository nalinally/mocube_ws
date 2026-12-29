"""
動画から、モジュールの位置をコマごとに測って CSV に書く.

  ros2 run mocube_vision track_video <場面.yaml> <動画> <出力.csv>

場面の YAML は scenes/ の例を参照。時刻は動画の中の時刻 [s] (コマの番号からは計算しない)。
camera ノードで撮った動画では、同じ名前の .csv にある、届いた時刻 (最初のコマを 0 とする) を使う。
"""

import csv
import os
import sys

import cv2
from mocube_vision.face_tracker import calibrate, FaceTracker, remove_common_motion
import yaml


def arrival_times(path):
    """Camera ノードが動画の横に置いた .csv の時刻 (最初のコマを 0 とする). 無ければ None."""
    times = os.path.splitext(path)[0] + '.csv'
    if not os.path.exists(times):
        return None
    with open(times, encoding='utf-8') as f:
        reader = csv.DictReader(f)
        if 'unix_time' not in (reader.fieldnames or []):
            return None
        stamps = [float(r['unix_time']) for r in reader]
    return [t - stamps[0] for t in stamps]


def frames(path, start, end, rotate180=False):
    """(時刻 [s], 白黒の画像) を start から end まで順に返す."""
    video = cv2.VideoCapture(path)
    if not video.isOpened():
        raise OSError(f'動画を開けません: {path}')
    stamps = arrival_times(path)
    if stamps is None:
        video.set(cv2.CAP_PROP_POS_MSEC, start * 1000.0)
    index = -1
    last = -1.0
    while True:
        index += 1
        if stamps is not None and index < len(stamps) and stamps[index] < start:
            # 初めから順に読み飛ばす (コマの番号と .csv の行をずらさないため)
            if not video.grab():
                return
            continue
        ok, image = video.read()
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        if stamps is not None:
            if index >= len(stamps):
                return
            t = stamps[index]
        # 動画の最後のコマは時刻が 0 で返ることがある
        if not ok or t > end or t <= last:
            return
        last = t
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        yield t, cv2.rotate(gray, cv2.ROTATE_180) if rotate180 else gray


def track(scene, path):
    """(射影変換の残ったずれ [マス], [(時刻, {ID: Pose か None}), ...]) を返す."""
    windows = {tuple(m['cell']): tuple(m['window']) for m in scene['modules'].values()}
    cells = {i: tuple(m['cell']) for i, m in scene['modules'].items()}
    trackers, rms, rows = None, None, []
    still_until = scene['start'] + scene.get('learn_s', 0.5)
    for t, gray in frames(path, scene['start'], scene['end'], scene.get('rotate180', False)):
        if trackers is None:
            homography, rms = calibrate(gray, windows)
            trackers = {i: FaceTracker(homography, m['cell'])
                        for i, m in scene['modules'].items()}
        if t < still_until:
            for tracker in trackers.values():
                tracker.learn(gray)
        poses = {i: tracker.update(gray) for i, tracker in trackers.items()}
        rows.append((t, remove_common_motion(poses, cells, scene['moving'])))
    return rms, rows


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if len(argv) != 3:
        print('usage: track_video <場面.yaml> <動画> <出力.csv>', file=sys.stderr)
        return 2
    with open(argv[0], encoding='utf-8') as f:
        scene = yaml.safe_load(f)
    rms, rows = track(scene, argv[1])
    with open(argv[2], 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'id', 'u', 'v', 'angle_deg', 'score'])
        for t, poses in rows:
            for i, p in poses.items():
                if p is not None:
                    writer.writerow([f'{t:.4f}', i, f'{p.u:.5f}', f'{p.v:.5f}',
                                     f'{p.angle:.3f}', f'{p.score:.4f}'])
    print(f'{len(rows)} コマ、射影変換の残ったずれ {rms * 113.1:.2f} mm: {argv[2]}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
