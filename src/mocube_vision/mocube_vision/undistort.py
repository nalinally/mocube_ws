"""
カメラの映像の、レンズによる歪み (たる型) を直した動画を作る. スライドなどに貼る用.

  ros2 run mocube_vision undistort 動画.mp4              # 動画_歪み補正.mp4 を同じフォルダに作る (1920x1080, H.264)
  ros2 run mocube_vision undistort 動画.mp4 --width 3840 # 4K のまま
  ros2 run mocube_vision undistort 動画.mp4 --audio      # 音も残す (既定では、会話が入らないよう音を消す)
  ros2 run mocube_vision undistort 写真.png              # 静止画
  ros2 run mocube_vision undistort 動画.mp4 -o フォルダ  # 別のフォルダに作る

元のファイルは変えない。同じ名前の出力がすでにあれば、上書きせずにやめる (--force で上書き)。

係数は、2026-12-29 に録った映像の中のまっすぐな物 (モニターの枠、柱、棚) が直線になるように決めた。
今の 4K カメラのもので、別のカメラや、画角の変わる設定では合わない。
"""

import argparse
import os
import subprocess
import sys

from mocube_vision.camera import FFMPEG, QUIET, windows_path
import numpy as np

# 直した半径 = 元の半径 / (1 + K1 r^2 + K2 r^4)。長さの単位は画像の幅の半分、中心は画像の真ん中からのずれ
K1, K2, CENTER_X, CENTER_Y = -0.1477, -0.0319, 0.0114, -0.0144
MARGIN = 0.2  # 直すと外へ広がる分の、まわりの余白 (幅に対する割合)
IMAGES = ('.png', '.jpg', '.jpeg')


def corrected(points):
    """元の画像の点を、直した位置にする."""
    offset = np.asarray(points, float) - (CENTER_X, CENTER_Y)
    r2 = np.sum(offset ** 2, axis=-1, keepdims=True)
    return offset / (1 + K1 * r2 + K2 * r2 ** 2) + (CENTER_X, CENTER_Y)


def crop_box(aspect):
    """直した画像の中で、黒い所が入らない、元と同じ縦横比のいちばん大きい範囲 (左, 上, 幅) を返す."""
    s = np.linspace(-1, 1, 201)
    h = 1 / aspect
    left = corrected(np.c_[-np.ones(201), s * h])[:, 0].max()
    right = corrected(np.c_[np.ones(201), s * h])[:, 0].min()
    top = corrected(np.c_[s, -np.full(201, h)])[:, 1].max()
    bottom = corrected(np.c_[s, np.full(201, h)])[:, 1].min()
    width = min(right - left, (bottom - top) * aspect) * 0.995  # 縁の補間で混ざる黒も除く
    return (left + right - width) / 2, (top + bottom - width / aspect) / 2, width


def filters(width, height, output_width):
    """映像のフィルタ (ffmpeg) を作る. 余白を足し、歪みを直し、黒い所を切り落として縮める."""
    aspect = width / height
    pad = [2 * round(MARGIN * v / 2) for v in (width, height)]
    full = [v + 2 * p for v, p in zip((width, height), pad)]
    # lenscorrection は、元の半径 / 直した半径 を、直した半径の 2 次と 4 次で表す (半径は対角の半分が 1)
    half = np.hypot(*full) / width
    source = np.linspace(0.01, 1.25, 200)
    ratio = 1 + K1 * source ** 2 + K2 * source ** 4
    r2 = (source / ratio / half) ** 2
    k1, k2 = np.linalg.lstsq(np.c_[r2, r2 ** 2], ratio - 1, rcond=None)[0]
    center = [(p + v / 2 + c * width / 2) / f
              for p, v, c, f in zip(pad, (width, height), (CENTER_X, CENTER_Y), full)]
    left, top, size = crop_box(aspect)
    unit = width / 2
    crop = [size * unit, size * unit / aspect,
            pad[0] + width / 2 + left * unit, pad[1] + height / 2 + top * unit]
    crop = [2 * int(v // 2) for v in crop]
    return ','.join((
        f'pad={full[0]}:{full[1]}:{pad[0]}:{pad[1]}',
        f'lenscorrection=cx={center[0]:.6f}:cy={center[1]:.6f}:k1={k1:.6f}:k2={k2:.6f}:i=bilinear',
        'crop={}:{}:{}:{}'.format(*crop),
        f'scale={output_width}:{2 * round(output_width / aspect / 2)}:flags=lanczos'))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('files', nargs='+', help='動画か静止画 (/mnt/c/ などの Windows のフォルダにあるもの)')
    parser.add_argument('--width', type=int, default=1920, help='出力の幅 [画素] (既定: %(default)s)')
    parser.add_argument('-o', '--output', help='出力のフォルダ (既定: 元と同じ)')
    parser.add_argument('--audio', action='store_true', help='音も残す')
    parser.add_argument('--force', action='store_true', help='同じ名前の出力があれば上書きする')
    args = parser.parse_args()
    import cv2

    for path in map(os.path.abspath, args.files):
        base, extension = os.path.splitext(path)
        still = extension.lower() in IMAGES
        if args.output:
            os.makedirs(args.output, exist_ok=True)
            base = os.path.join(os.path.abspath(args.output), os.path.basename(base))
        output = base + '_歪み補正' + (extension if still else '.mp4')
        if os.path.exists(output) and not args.force:
            sys.exit(f'すでにあります (--force で上書き): {output}')
        video = cv2.VideoCapture(path)
        size = int(video.get(cv2.CAP_PROP_FRAME_WIDTH)), int(video.get(cv2.CAP_PROP_FRAME_HEIGHT))
        video.release()
        if not all(size):
            sys.exit(f'読めません: {path}')
        chain = filters(*size, args.width)
        # H.264 の yuv420p にする。HEVC は PowerPoint で再生できないことがある
        codec = (['-vf', chain, '-frames:v', '1', '-update', '1'] if still else
                 ['-fps_mode', 'passthrough', '-vf', chain + ',format=nv12', '-c:v', 'h264_qsv',
                  '-global_quality', '20',
                  *(['-map', '0:v', '-map', '0:a?', '-c:a', 'aac'] if args.audio else ['-an']),
                  '-movflags', '+faststart'])
        subprocess.run([FFMPEG, *QUIET, '-i', windows_path(path), *codec, '-y',
                        windows_path(output)], check=True, stdin=subprocess.DEVNULL, cwd='/mnt/c')
        print(output)


if __name__ == '__main__':
    main()
