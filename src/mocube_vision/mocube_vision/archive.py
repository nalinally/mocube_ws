"""
real.launch.py で録った動画を圧縮し、Drive に置いてから、C ドライブの元の映像を消す.

  ros2 run mocube_vision archive            # 予約してある動画を順に片づける

real.launch.py が終了時に、録った動画を予約の一覧 (~/.ros/mocube/archive_pending.txt) に書き、これを裏で
起動する。途中で止まっても一覧に残るので、次に起動したときに続きをする。経過は archive.log。
一覧にない動画には触らない。

元の映像を消すのは、次の全部を確かめたあとだけ。
  1. 圧縮した動画のコマ数が、コマの時刻の .csv の行数 (画面録画では元の映像のコマ数) と同じ
  2. Drive のフォルダから読み直した中身が、手元のものと同じ
  3. Drive のファイルに本当の ID がついた (上がりきるまでは仮の ID 'local-...' がついている)
"""

import csv
import fcntl
import glob
import hashlib
import os
import shutil
import subprocess
import sys
import time

from mocube_vision.camera import FFMPEG, QUIET, windows_path

STATE = os.path.expanduser('~/.ros/mocube')
PENDING = os.path.join(STATE, 'archive_pending.txt')
LOCK = os.path.join(STATE, 'archive.lock')
LOG = os.path.join(STATE, 'archive.log')
DRIVE = '/mnt/g/*/09_写真_動画/mocube(ラッピニ)'
POWERSHELL = '/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe'
UPLOAD_TIMEOUT = 3600.0


class ArchiveError(Exception):
    pass


def reserve(video):
    """動画 (.mkv) を予約の一覧に足す."""
    os.makedirs(STATE, exist_ok=True)
    with open(PENDING, 'a', encoding='utf-8') as f:
        f.write(video + '\n')


def pending():
    try:
        with open(PENDING, encoding='utf-8') as f:
            return list(dict.fromkeys(line.strip() for line in f if line.strip()))
    except FileNotFoundError:
        return []


def forget(video):
    rest = [v for v in pending() if v != video]
    temporary = PENDING + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as f:
        f.writelines(v + '\n' for v in rest)
    os.replace(temporary, PENDING)


def frame_count(video):
    result = subprocess.run(
        [FFMPEG, '-hide_banner', '-loglevel', 'error', '-i', windows_path(video), '-map', '0:v',
         '-c', 'copy', '-f', 'null', '-progress', 'pipe:1', '-'],
        capture_output=True, text=True, stdin=subprocess.DEVNULL, cwd='/mnt/c')
    counts = [line for line in result.stdout.splitlines() if line.startswith('frame=')]
    if result.returncode or not counts:
        raise ArchiveError(f'動画を読めません: {video}')
    return int(counts[-1].split('=')[1])


def compress(video, output):
    """
    カメラの映像は HEVC にして、横に .wav があればその音を入れる.

    すでに圧縮してある画面録画は、入れ物だけ .mp4 に変える。
    """
    if video.endswith('_PC.mkv'):
        codec = ['-c', 'copy']
    else:
        codec = ['-fps_mode', 'passthrough', '-vf', 'format=nv12', '-c:v', 'hevc_qsv',
                 '-global_quality', '22', '-tag:v', 'hvc1']
    sound = os.path.splitext(video)[0] + '.wav'
    extra, mix = [], []
    if os.path.exists(sound):
        extra = ['-i', windows_path(sound)]
        mix = ['-map', '1:a', '-c:a', 'aac', '-b:a', '160k']
    subprocess.run(
        [FFMPEG, *QUIET, '-i', windows_path(video), *extra, '-map', '0:v', *mix, *codec,
         '-movflags', '+faststart', '-y', windows_path(output)],
        check=True, stdin=subprocess.DEVNULL, cwd='/mnt/c')


def digest(path):
    with open(path, 'rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def copy_checked(source, folder):
    """Folder に写して中身を確かめる. 同じ名前で中身の違うファイルがあれば上書きしない."""
    target = os.path.join(folder, os.path.basename(source))
    if not os.path.exists(target):
        shutil.copyfile(source, target)
    if digest(source) != digest(target):
        raise ArchiveError(f'Drive の写しの中身が違います: {target}')
    return target


def drive_id(path):
    """Drive がつけた ID. 上がりきるまでは 'local-' で始まる. 読めなければ ''."""
    name = windows_path(path).replace('/', '\\').replace("'", "''")
    result = subprocess.run(
        [POWERSHELL, '-NoProfile', '-Command',
         f"Get-Content -LiteralPath '{name}' -Stream user.drive.id"],
        capture_output=True, stdin=subprocess.DEVNULL, cwd='/mnt/c')
    return result.stdout.decode('utf-8', 'replace').strip()


def wait_uploaded(paths, timeout=UPLOAD_TIMEOUT, read_id=drive_id, sleep=time.sleep):
    deadline = time.monotonic() + timeout
    for path in paths:
        while True:
            found = read_id(path)
            if found and not found.startswith('local'):
                break
            if time.monotonic() > deadline:
                raise ArchiveError(f'Drive に上がったことを確かめられません: {path}')
            sleep(5.0)


def archive(video, folder, log=print):
    """1 本を片づける. 確かめられなければ ArchiveError を出し、元の映像は残す."""
    stem = os.path.splitext(video)[0]
    times = stem + '.csv'
    if not os.path.exists(times):
        raise ArchiveError(f'時刻の .csv がありません: {times}')
    output = stem + '.mp4'
    compress(video, output)
    frames = frame_count(output)
    if video.endswith('_PC.mkv'):
        expected = frame_count(video)
    else:
        with open(times, encoding='utf-8') as f:
            expected = sum(1 for _ in csv.DictReader(f))
    if frames != expected:
        raise ArchiveError(f'コマ数が合いません ({frames} と {expected}): {video}')
    copies = [copy_checked(path, folder) for path in (output, times)]
    log(f'Drive に置きました。上がるのを待ちます: {copies[0]}')
    wait_uploaded(copies)
    before, after = os.path.getsize(video), os.path.getsize(output)
    for path in (video, output, times, stem + '.wav'):
        if os.path.exists(path):
            os.remove(path)
    log(f'終わりました ({before / 1e6:.0f} MB -> {after / 1e6:.0f} MB): {copies[0]}')


def recording():
    """Camera ノードが動いているか (録画の間は PC に負荷をかけない)."""
    return subprocess.run(['pgrep', '-f', 'lib/mocube_vision/camera'],
                          stdout=subprocess.DEVNULL).returncode == 0


def main(args=None):
    os.makedirs(STATE, exist_ok=True)

    def log(text):
        print(f'{time.strftime("%Y-%m-%d %H:%M:%S")} {text}', flush=True)
    with open(LOCK, 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return 0  # ほかで動いているものが、一覧の残りも片づける
        failed = set()
        while True:
            videos = [v for v in pending() if v not in failed]
            if not videos:
                return 1 if failed else 0
            while recording():
                time.sleep(5.0)
            video = videos[0]
            if not os.path.exists(video):
                log(f'もう無いので飛ばします: {video}')
                forget(video)
                continue
            folders = glob.glob(DRIVE)
            try:
                if not folders:
                    raise ArchiveError(f'Drive のフォルダがありません: {DRIVE}')
                archive(video, folders[0], log)
                forget(video)
            except (ArchiveError, OSError, subprocess.CalledProcessError) as e:
                log(f'片づけられませんでした。元の映像は残しています: {e}')
                failed.add(video)


if __name__ == '__main__':
    sys.exit(main())
