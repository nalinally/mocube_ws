"""
動画で測った位置 (track_video の CSV) を、rosbag の推定 (/module_states) と比べる.

  ros2 run mocube_vision compare_bag <測定.csv> <rosbag.mcap> <動いた ID> <動き出しの時刻 HH:MM:SS> <図.png>

動画と rosbag の時刻のずれは、動いた高さと、動画で見た傾きと IMU の傾きが最もよく重なるように合わせる。
"""

import csv
import datetime
import sys

import numpy as np

EDGE_MM = 113.1


def read_csv(path):
    """{ID: 配列 [時刻, u, v, 傾き, 一致度]}."""
    rows = {}
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            rows.setdefault(int(r['id']), []).append(
                [float(r[k]) for k in ('t', 'u', 'v', 'angle_deg', 'score')])
    return {i: np.array(v) for i, v in rows.items()}


def read_bag(path, start, seconds, ids):
    """(推定 {ID: [時刻, x, z] [マス]}, 指令 [(時刻, ID, サーボ, 角度)], IMU {ID: [時刻, 傾き]})."""
    from mocube_msgs.msg import ModuleStates, ServoCommands
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from sensor_msgs.msg import Imu
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
    imu_topics = {f'/mocube_{i}/imu/data': i for i in ids}
    reader.set_filter(StorageFilter(topics=['/module_states', '/servo_commands', *imu_topics]))
    reader.seek(int(start * 1e9))
    states, commands, imu, last = {}, [], {}, {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp / 1e9 - start
        if t > seconds:
            break
        if topic == '/module_states':
            for m in deserialize_message(data, ModuleStates).modules:
                if m.localized:
                    states.setdefault(m.id, []).append(
                        [t, m.position.x * 1000 / EDGE_MM, m.position.z * 1000 / EDGE_MM])
        elif topic == '/servo_commands':
            for c in deserialize_message(data, ServoCommands).commands:
                key = (c.module_id, c.servo)
                if last.get(key) != c.angle:
                    last[key] = c.angle
                    commands.append((t, c.module_id, c.servo, c.angle))
        else:
            q = deserialize_message(data, Imu).orientation
            pitch = np.degrees(np.arcsin(np.clip(2 * (q.w * q.y - q.z * q.x), -1, 1)))
            imu.setdefault(imu_topics[topic], []).append([t, pitch])
    return ({i: np.array(v) for i, v in states.items()}, commands,
            {i: np.array(v) for i, v in imu.items()})


def align(vision, imu, guess, reach=0.4):
    """
    IMU の傾き (画像では符号が逆) に重なる、動画の時刻 - rosbag の時刻. (ずれ, 相関) を返す.

    傾きが小さい回では合わせられないので、guess (動き出しから決めた値) のまま、相関 -1 を返す。
    """
    best = (guess, -1.0)
    grid = np.arange(0.0, 5.0, 0.02)
    for offset in np.arange(guess - reach, guess + reach, 0.01):
        total, count = 0.0, 0
        for i, rows in imu.items():
            seen = vision.get(i)
            if seen is None or np.ptp(seen[:, 3]) < 1.0:
                continue
            a = np.interp(grid + offset, seen[:, 0], seen[:, 3])
            b = -np.interp(grid, rows[:, 0], rows[:, 1])
            if a.std() > 0.1 and b.std() > 0.1:
                total += np.corrcoef(a, b)[0, 1] * a.std()
                count += a.std()
        if count and total / count > best[1]:
            best = (float(offset), float(total / count))
    return best


def onset(rows, cell, threshold=0.012):
    """この面が動き出した動画の時刻."""
    moved = np.hypot(rows[:, 1] - cell[0], rows[:, 2] - cell[1])
    return float(rows[np.argmax(moved > threshold), 0])


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if len(argv) != 5:
        print(__doc__, file=sys.stderr)
        return 2
    vision = read_csv(argv[0])
    moving = int(argv[2])
    day = argv[1].rsplit('_', 1)[0][-8:]
    start = datetime.datetime.strptime(f'{day} {argv[3]}', '%Y%m%d %H:%M:%S.%f').timestamp()
    states, commands, imu = read_bag(argv[1], start, 14.0, list(vision))
    seen = vision[moving]
    first = seen[:8, 1:3].mean(0)
    offset, corr = align(vision, imu, onset(seen, first) - 0.15)
    how = f'傾きの相関 {corr:.2f}' if corr > -1.0 else '傾きが小さいので、動き出しで合わせた'
    print(f'動画の時刻 - rosbag の時刻 {offset:.2f} s ({how})')
    state = states[moving]
    t = seen[:, 0] - offset
    real = seen[:, 2] - first[1]
    guess = np.interp(t, state[:, 0], state[:, 2] - state[0, 2])
    for q in (0, 1, 2, 3, 3.5, 5, 7, 8.4, 10.5):
        j = int(np.argmin(np.abs(t - q)))
        print(f'  {q:4.1f} s  画像 {real[j]:+.3f}  推定 {guess[j]:+.3f}  差 {guess[j] - real[j]:+.3f}')

    for name, (a, b) in {'速い区間': (0.8, 2.0), '遅い区間': (4.2, 6.0)}.items():
        part = (t > a) & (t < b)
        angle = max((abs(c[3]) for c in commands if c[0] < a and abs(c[3]) > 0
                     and not any(d[0] < a and d[0] > c[0] and d[1:3] == c[1:3] for d in commands)),
                    default=0.0)
        speed = abs(np.polyfit(t[part], real[part], 1)[0]) * EDGE_MM
        print(f'  {name}: 指令 {angle:.2f} で {speed:.1f} mm/s'
              f' (指令どおりの速さの {speed / (angle * 2.5705):.3f} 倍)')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    axes[0].plot(t, real, label='image')
    axes[0].plot(t, guess, '--', label='estimate (/module_states)')
    axes[0].set_ylabel(f'ID{moving} vertical progress [module]')
    for i, rows in sorted(vision.items()):
        axes[1].plot(rows[:, 0] - offset, rows[:, 3], label=f'ID{i}')
    axes[1].set_ylabel('tilt in image [deg]')
    axes[1].set_xlabel('time from command [s]')
    for a in axes:
        a.grid(alpha=0.3)
        a.legend()
    axes[1].set_xlim(-0.5, 11)
    figure.tight_layout()
    figure.savefig(argv[4], dpi=110)
    return 0


if __name__ == '__main__':
    sys.exit(main())
