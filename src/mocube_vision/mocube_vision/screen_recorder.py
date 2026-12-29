"""
screen_recorder: Windows の全モニターを、並びのとおりに 1 本の動画に録画する.

  ros2 run mocube_vision screen_recorder <出力.mkv>       # Ctrl+C で止める

縦置きのモニターは回して並べる。モニターの並びを調べられなければ、1 つ目のモニターだけを録画する。

real.launch.py record:=true が起動する。音は録らない。録画の始まりの時刻 (rosbag と同じ時計) を
<出力>.csv に、1 秒ごとの「UNIX 時刻, 録画の中の時刻 [s]」として書く。
"""

import base64
import csv
import os
import signal
import subprocess
import sys
import time

from mocube_vision.camera import FFMPEG, QUIET, windows_path


FPS = 30
MAX_SIDE = 4096  # h264_qsv で録画できる一辺の画素数
# 画面の向き (90 度単位) -> 取り込んだ画像を正しい向きに直すフィルタ
TURNS = {0: '', 1: ',transpose=clock', 2: ',hflip,vflip', 3: ',transpose=cclock'}
# つながっているモニターごとに「x y 幅 高さ 向き」を、実際の画素数で出す
LIST_MONITORS = r"""
Add-Type -TypeDefinition @"
using System; using System.Runtime.InteropServices;
public class Monitors {
  [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)] public struct Device {
    public int cb; [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)] public string Name;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)] public string Text; public int Flags;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)] public string Id;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)] public string Key; }
  [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)] public struct Mode {
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)] public string Name;
    public short Spec, Driver, Size, Extra; public int Fields, X, Y, Orientation, Fixed;
    public short Color, Duplex, YRes, TT, Collate;
    [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 32)] public string Form;
    public short LogPixels; public int Bits, Width, Height, Flags, Frequency;
    public int a, b, c, d, e, f, g, h; }
  [DllImport("user32.dll", CharSet = CharSet.Unicode)]
  static extern bool EnumDisplayDevices(string n, int i, ref Device d, int f);
  [DllImport("user32.dll", CharSet = CharSet.Unicode)]
  static extern bool EnumDisplaySettings(string n, int i, ref Mode m);
  public static void List() {
    var d = new Device(); d.cb = Marshal.SizeOf(d);
    for (int i = 0; EnumDisplayDevices(null, i, ref d, 0); i++) {
      var m = new Mode(); m.Size = (short)Marshal.SizeOf(m);
      if ((d.Flags & 1) != 0 && EnumDisplaySettings(d.Name, -1, ref m))
        Console.WriteLine(m.X + " " + m.Y + " " + m.Width + " " + m.Height + " " + m.Orientation);
      d.cb = Marshal.SizeOf(d); } } }
"@
[Monitors]::List()
"""


def parse_monitors(text):
    """LIST_MONITORS の出力 -> [(x, y, 幅, 高さ, 向き)] (ddagrab の番号順)."""
    rows = [line.split() for line in text.splitlines()]
    return [tuple(int(v) for v in row) for row in rows
            if len(row) == 5 and all(v.lstrip('-').isdigit() for v in row)]


def find_monitors():
    """つながっているモニター. 調べられなければ空."""
    code = base64.b64encode(LIST_MONITORS.encode('utf-16-le')).decode()
    try:
        return parse_monitors(subprocess.run(
            ['powershell.exe', '-NoProfile', '-EncodedCommand', code], cwd='/mnt/c',
            stdin=subprocess.DEVNULL, capture_output=True, text=True, errors='replace',
            timeout=15).stdout)
    except (OSError, subprocess.TimeoutExpired):
        return []


def capture_graph(monitors, fps=FPS):
    """全モニターを取り込んで並べる ffmpeg のフィルタ."""
    if len(monitors) < 2:
        return f'ddagrab=output_idx=0:framerate={fps},hwdownload,format=bgra,format=nv12'
    left, top = min(m[0] for m in monitors), min(m[1] for m in monitors)
    parts, places = [], []
    for i, (x, y, _, _, turn) in enumerate(monitors):
        parts.append(f'ddagrab=output_idx={i}:framerate={fps},hwdownload,format=bgra,format=nv12'
                     f'{TURNS[turn]}[m{i}]')
        places.append(f'{x - left}_{y - top}')
    graph = ';'.join(parts) + ';' + ''.join(f'[m{i}]' for i in range(len(monitors)))
    graph += f"xstack=inputs={len(monitors)}:layout={'|'.join(places)}:fill=black"
    width = max(m[0] + m[2] for m in monitors) - left
    height = max(m[1] + m[3] for m in monitors) - top
    if max(width, height) > MAX_SIDE:
        scale = MAX_SIDE / max(width, height)
        graph += f',scale={int(width * scale) // 2 * 2}:{int(height * scale) // 2 * 2}'
    return graph


def command(ffmpeg, output, monitors=(), fps=FPS):
    source = capture_graph(monitors, fps)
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
    monitors = find_monitors()
    if not monitors:
        print('モニターの並びを調べられないので、1 つ目のモニターだけを録画します', file=sys.stderr)
    process = subprocess.Popen(
        command(FFMPEG, video, monitors), stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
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
