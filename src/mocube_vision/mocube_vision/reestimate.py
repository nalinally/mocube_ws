"""
rosbag の指令と赤外線から、画面を出さずに推定をやり直す (state_estimator と同じ計算を速く行う).

  ros2 run mocube_vision reestimate <rosbag.mcap>...     # 記録した推定との差を出す

時刻は rosbag に記録された時刻で進めるので、実時間よりずっと速く終わる。
"""

import sys

from mocube_estimator.estimator import DEFAULT_ORIGIN_ID, Estimator
from mocube_estimator.state_estimator import NO_RECEPTION, UNKNOWN_SENDER
import numpy as np

EDGE_MM = 113.1
SPEED_GAIN_MM = 2.5705
STEP_S = 0.02


def read_inputs(path):
    """(時刻, 種類, メッセージ) を順に返す. 種類は 'modules', 'servo_commands', 'module_states'."""
    from mocube_msgs.msg import Modules, ModuleStates, ServoCommands
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    types = {'/modules': Modules, '/servo_commands': ServoCommands, '/module_states': ModuleStates}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
    reader.set_filter(StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        yield stamp * 1e-9, topic[1:], deserialize_message(data, types[topic])


def recorded_origin(messages):
    """記録したときに原点に固定されていたモジュールの ID. 分からなければ既定の ID."""
    last = None
    for _, kind, msg in messages:
        if kind == 'module_states' and any(m.localized for m in msg.modules):
            last = msg
    for m in last.modules if last else ():
        if m.localized and max(map(abs, (m.position.x, m.position.y, m.position.z))) < 1e-9:
            return m.id
    return DEFAULT_ORIGIN_ID


def reestimate(messages, up_speed_ratio=0.855, origin_id=DEFAULT_ORIGIN_ID, on_step=None):
    """
    推定をやり直し、(やり直した推定, 記録した推定) を {ID: [[時刻, x, y, z [m]], ...]} で返す.

    on_step(estimator, 前の時刻, 今の時刻) は 1 歩ごとに呼ぶ (画像の測定を入れるのに使う)。
    """
    from mocube_msgs.msg import ServoCommand
    estimator = Estimator(EDGE_MM / 1000, SPEED_GAIN_MM / 1000, origin_id=origin_id,
                          up_speed_ratio=up_speed_ratio)
    processed, result, recorded = {}, {}, {}
    now = None
    for t, kind, msg in messages:
        while now is not None and now < t:
            step = min(STEP_S, t - now)
            estimator.step(step, now + step)
            if on_step:
                on_step(estimator, now, now + step)
            now += step
            if t - now < 1e-9:
                now = t
            for m in estimator.modules.values():
                if m.localized:
                    result.setdefault(m.id, []).append([now, *m.position])
        now = t
        if kind == 'servo_commands':
            for c in msg.commands:
                if c.mode == ServoCommand.POSITION:
                    estimator.set_servo(c.module_id, c.servo, c.angle)
                elif c.mode == ServoCommand.FREE and c.servo == ServoCommand.ALL_SERVOS:
                    estimator.free_module(c.module_id)
                elif c.mode == ServoCommand.FREE:
                    estimator.set_servo(c.module_id, c.servo, None)
        elif kind == 'modules':
            estimator.update_modules((m.id, m.online) for m in msg.modules)
            estimator.place_anchor(t)
            for m in msg.modules:
                for r in m.receivers:
                    if (r.address in (NO_RECEPTION, UNKNOWN_SENDER)
                            or r.t <= processed.get((m.id, r.face), 0.0)):
                        continue
                    if estimator.observe(m.id, r.face, r.address, r.t):
                        processed[(m.id, r.face)] = r.t
        else:
            for m in msg.modules:
                if m.localized:
                    p = m.position
                    recorded.setdefault(m.id, []).append([t, p.x, p.y, p.z])
    return ({i: np.array(v) for i, v in result.items()},
            {i: np.array(v) for i, v in recorded.items()})


def largest_difference(a, b):
    """2 つの推定の差の最大 [mm] (両方がある時刻で比べる)."""
    inside = b[(b[:, 0] >= a[0, 0]) & (b[:, 0] <= a[-1, 0])]
    if not len(inside):
        return float('nan')
    values = [np.interp(inside[:, 0], a[:, 0], a[:, k]) - inside[:, k] for k in (1, 2, 3)]
    return float(np.abs(values).max() * 1000)


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if not argv:
        print(__doc__, file=sys.stderr)
        return 2
    for path in argv:
        messages = list(read_inputs(path))
        origin = recorded_origin(messages)
        result, recorded = reestimate(messages, origin_id=origin)
        text = '  '.join(f'ID{i} {largest_difference(result[i], recorded[i]):.1f}'
                         for i in sorted(result) if i in recorded)
        print(f'{path}\n  原点 ID{origin}、記録した推定との差の最大 [mm]: {text}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
