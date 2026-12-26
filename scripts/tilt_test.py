#!/usr/bin/env python3
"""
奥のモジュールの F 面で手前のモジュールを上げ下げし、止めている間の傾きを IMU で測る (上移動傾き試験).

起動すると、奥 (駆動) と手前の ID を聞く。1 試行が終わると次の ID を聞くので、続けて組み合わせを変えられる。
  4 2 : 奥 ID4・手前 ID2 で測る    r : 直前と同じ組み合わせをもう一度    q : 終わる

ID を入れたあとの流れ (それぞれ、Enter の前にしておくことを表示する):
  Enter -> d 面を下にして水平に置いた姿勢で IMU を較正 (calibrate_imu の mode 0)
  Enter -> l 面 (r 面の反対側) を下にして置いた姿勢で較正 (mode 3。mode 0 が済んでいないとできないので、この順)
  Enter -> 試験の位置に付けた姿勢で水平を取り直す (mode 0) -> そのまま動かし始める
  この 3 つの較正は、前に済ませたモジュールでも、r でくり返すときも、試行ごとに必ず行う。
  較正に失敗したら理由を出して、同じところをもう一度聞く。q でその試行をやめる。

1 往復の動き (揃った位置から始める):
  上げる (--up-time) -> 止めて測る [上げ] -> さらに上げる (--extra-time)
  -> 同じだけ下げる -> 止めて測る [下げ] -> 初めの位置へ下げる
[上げ] と [下げ] は (時間で見て) 同じ高さで、直前に動いた向きだけが違う。その差 (上げ - 下げ) が、
カメラの解析で出した「上げているときと下げているときの傾きの差」にあたる。
動いている間の IMU は振動で 1〜2 度ばらつくので使わず、止めてから --settle 秒後以降の平均を使う。

傾き (どちらも奥に対する手前の値で、手前 - 奥):
  面内: F 面に沿った首振り (x 軸まわり)。手前の側から F 面を見て、反時計まわりが +
  前後: 手前へ倒れる向きが +
取り付けの傾きは config/imu_calibration.json (上の較正の結果。state_estimator が書く) で直す。
つないだまま水平の較正をすると、その時点の 2 台の傾きの差が 0 になる (上げ - 下げの差には影響しない)。

real.launch.py が動いている状態で、ROS の環境を読み込んでから実行する:
  python3 scripts/tilt_test.py
  python3 scripts/tilt_test.py --back 4 --front 2 --cycles 3 --note 換装後
  python3 scripts/tilt_test.py --back 4 --front 2 --dry-run    # 較正も動作もせず、今の傾きだけ測る

動かしている間に Enter を押すと、全モジュールの全サーボを脱力してその試行をやめる
(脱力すると手前が落ちるので、手で受けられるようにしておく)。
Ctrl+C では 0 (停止) を送って終わる。引っかかり検出は ir_return_test.py と同じ (--stall-current)。
結果は測定ごとに ~/.ros/mocube/tilt_test/<日時>.csv に書く (--output で変えられる)。
"""

import argparse
from collections import defaultdict, deque
import csv
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

from ir_return_test import (
    add_stall_arguments, drive, FLUSH_WAIT, FreeRequested, IrReturnTest, peak, StallDetector)
from mocube_estimator.imu import load_calibrations
from mocube_msgs.srv import CalibrateImu
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu

SERVO_F = 2            # F 面のサーボ
UP = -1                # 手前が上がる回転の向き。F 面は正回転で隣が下がる (mocube_estimator の geometry.DRIVES)
CALIBRATION_FILE = Path(__file__).resolve().parents[1] / 'config' / 'imu_calibration.json'
MAX_STD_DEG = 0.5      # 測っている間のばらつきがこれより大きければ、揺れていたとみなして印をつける
MIN_SAMPLES = 10       # 平均に要る IMU の数 (20 Hz なので 0.5 秒分)
IR_FRESH = 1.0         # 隣接を確かめるとき、これより新しい受信だけを見る [s]
CALIBRATE_TIMEOUT = 5.0  # calibrate_imu の返事を待つ上限 [s]
YAW_UNSET_DEG = 0.05   # 較正の鉛直まわりの向きがこれより 0 に近ければ、向きの較正をしていないとみなす


class TrialError(RuntimeError):
    """この試行を続けられない (理由を表示して、次の ID を聞く)."""


def tilt_degrees(up):
    """モジュールの軸で見た鉛直上向き (N x 3) から (面内, 前後) の傾き [deg]."""
    up = np.atleast_2d(up)
    return np.degrees(np.column_stack([
        np.arctan2(up[:, 1], up[:, 2]), np.arctan2(-up[:, 0], up[:, 2])]))


def front_is_set(rotation):
    """較正の回転に、LEFT_DOWN などで決めた鉛直まわりの向きが入っているか."""
    yaw = math.atan2(rotation[1][0] - rotation[0][1], rotation[0][0] + rotation[1][1])
    return abs(math.degrees(yaw)) > YAW_UNSET_DEG


class TiltTest(IrReturnTest):

    def __init__(self, stall):
        super().__init__('tilt_test', stall)
        self.macs = {}
        self._imu = defaultdict(lambda: deque(maxlen=400))  # ID -> (受けた時刻 [monotonic], 加速度)
        self._imu_subscriptions = {}
        self._lines = queue.Queue()
        self._running = False
        self._closed = False
        self._calibrate = self.create_client(CalibrateImu, 'calibrate_imu')
        threading.Thread(target=self._read_lines, daemon=True).start()

    # ---- 標準入力 (読むのは 1 スレッドだけ。動かしている間の Enter は脱力、それ以外は答え) ----

    def _read_lines(self):
        for line in sys.stdin:
            if self._running:
                self._free_requested.set()
            else:
                self._lines.put(line.strip())
        self._closed = True

    def ask(self, prompt):
        """1 行聞く. 待つ間も spin する。標準入力が閉じていれば None."""
        # 聞く前に打たれた Enter (二度押しなど) で先へ進まないよう捨てる
        while not self._lines.empty():
            self._lines.get_nowait()
        print(prompt, end='', flush=True)
        while True:
            closed = self._closed  # 閉じる前に読めた行を取りこぼさないよう、先に見ておく
            try:
                return self._lines.get_nowait()
            except queue.Empty:
                if closed:
                    return None
                self.spin_for(0.05, check_enter=False)

    def calibrate(self, mode, ids):
        """calibrate_imu を呼んで (成功したか, 説明) を返す."""
        if not self._calibrate.wait_for_service(timeout_sec=CALIBRATE_TIMEOUT):
            return False, 'calibrate_imu が見つかりません (state_estimator が動いているか確認してください)'
        future = self._calibrate.call_async(CalibrateImu.Request(mode=mode, ids=list(ids)))
        end = time.monotonic() + CALIBRATE_TIMEOUT
        while not future.done() and time.monotonic() < end:
            self.spin_for(0.05, check_enter=False)
        if not future.done():
            return False, 'calibrate_imu の返事がありません'
        return future.result().success, future.result().message

    def set_running(self, running):
        self._free_requested.clear()
        self._running = running

    # ---- 購読 ----

    def _on_modules(self, msg):
        super()._on_modules(msg)
        for module in msg.modules:
            self.macs[module.id] = module.mac
            if module.id not in self._imu_subscriptions:
                self._imu_subscriptions[module.id] = self.create_subscription(
                    Imu, f'mocube_{module.id}/imu/data_raw',
                    lambda m, i=module.id: self._on_imu(i, m), 50)

    def _on_imu(self, module_id, msg):
        a = msg.linear_acceleration
        self._imu[module_id].append((time.monotonic(), (a.x, a.y, a.z)))

    def accel_since(self, module_id, since):
        return np.array([a for t, a in self._imu[module_id] if t >= since])

    def f_neighbor(self, module_id):
        """module_id の F 面が最近受けたビーコンの送信元 ID. なければ None."""
        found = [(t, sender) for (receiver, face, sender), t in self._last.items()
                 if receiver == module_id and face == 'f' and time.time() - t < IR_FRESH]
        return max(found)[1] if found else None


def load_rotations(node, ids, path):
    """{ID: IMU の軸 -> モジュールの軸の回転}. 較正が足りなければ警告する."""
    log = node.get_logger()
    calibrations = load_calibrations(str(path))
    rotations = {}
    for i in ids:
        calibration = calibrations.get(node.macs[i])
        if calibration is None:
            raise TrialError(f'ID{i} の IMU が較正されていません')
        if not front_is_set(calibration.rotation):
            log.warn(f'ID{i} は向きの較正をしていないようです。面内と前後の傾きが混ざります')
        rotations[i] = calibration.rotation
    return rotations


def calibrate_step(node, title, todo, mode, ids):
    """Enter の前にしておくことを表示し、Enter で較正する. 成功するまで繰り返す."""
    print(f'\n■ {title}\n  Enter の前に:')
    for line in todo:
        print(f'    - {line}')
    while True:
        answer = node.ask('  できたら Enter (q = この試行をやめる): ')
        if answer is None or answer.lower() == 'q':
            raise TrialError('較正の途中でやめました (動かしていません)')
        if answer:
            print('  Enter だけ、または q を入れてください')
            continue
        ok, message = node.calibrate(mode, ids)
        if not ok and '値が足りません' in message:
            # PC の時計が飛ぶと (WSL で約 30 秒ごと)、推定器が貯めた値を捨てる。貯まるのを待ってやり直す
            print('  IMU の値が貯まるのを待っています。そのまま動かさないでください...')
            node.spin_for(3.0, check_enter=False)
            ok, message = node.calibrate(mode, ids)
        print(f"  {'較正しました' if ok else '較正できませんでした'}: {message}")
        if ok:
            return
        print('  姿勢を直して、もう一度 Enter を押してください')


def calibrate_pair(node, back, front, args):
    """動かす前の較正. 最後の Enter のあとは、そのまま動かし始める."""
    ids = [back, front]
    names = f'奥 ID{back} と手前 ID{front}'
    still = 'そのまま 2 秒以上、動かさずに待つ (手で持たない)'
    calibrate_step(
        node, '1/3: d 面を下にして較正 (水平)',
        [f'{names} を、d 面を下にして水平な所に置く', still],
        CalibrateImu.Request.LEVEL, ids)
    calibrate_step(
        node, '2/3: l 面を下にして較正',
        [f'{names} を、l 面 (r 面の反対側) を下にして置く', still],
        CalibrateImu.Request.LEFT_DOWN, ids)
    calibrate_step(
        node, '3/3: 試験の位置で水平を取り直す → ※ この Enter のあと、すぐに動き始めます',
        [f'奥 ID{back} を水平に固定し、その f 面に手前 ID{front} を揃った位置で付ける',
         f'手前 ID{front} の上に 1/2 マス以上の空きを作り、下に緩衝材を置く',
         'カメラの録画を始め、画面の ID を映して、軽く 1 回叩く (IMU と時刻を合わせるため)',
         '手を離して、2 秒以上動かさずに待つ',
         f'動き: 手前が上がって止まる → 下がって止まる、を {args.cycles} 往復。途中の Enter で全サーボを脱力'],
        CalibrateImu.Request.LEVEL, ids)


def measure(node, back, front, rotations, args):
    """止まったまま --hold 秒待ち、--settle 秒後以降の平均の傾きを dict で返す."""
    since = time.monotonic() + args.settle
    node.spin_for(args.hold)
    result = {'std_deg': 0.0}
    tilts = {}
    for name, i in (('back', back), ('front', front)):
        accel = node.accel_since(i, since)
        if len(accel) < MIN_SAMPLES:
            raise TrialError(f'ID{i} の IMU の値が足りません ({len(accel)} 個)')
        up = accel @ rotations[i].T
        tilts[name] = tilt_degrees(up.mean(axis=0))[0]
        result['std_deg'] = max(result['std_deg'], float(tilt_degrees(up).std(axis=0).max()))
        result[f'{name}_plane_deg'], result[f'{name}_lean_deg'] = map(float, tilts[name])
    relative = tilts['front'] - tilts['back']
    result['plane_deg'], result['lean_deg'] = map(float, relative)
    return result


def show(label, m):
    shaky = '  ※揺れています (触っていないか確認)' if m['std_deg'] > MAX_STD_DEG else ''
    print(f"  {label}: 面内 {m['plane_deg']:+6.2f}°  前後 {m['lean_deg']:+6.2f}°"
          f"   (奥 {m['back_plane_deg']:+.2f}°, 手前 {m['front_plane_deg']:+.2f}°, "
          f"ばらつき {m['std_deg']:.2f}°){shaky}", flush=True)


def move(node, back, angle, seconds, what, ir_since=None):
    """奥の F 面のサーボを回して止める. 引っかかったら TrialError."""
    kind, reason = drive(node, back, SERVO_F, angle, seconds, ir_since)
    node.send(back, SERVO_F, 0.0)
    if kind == 'stall':
        raise TrialError(f'{what}中に引っかかったので止めました ({reason}, {peak(node)})')


def check_online(node, back, front, args):
    """2 台がオンラインになるのを待つ."""
    end = time.monotonic() + args.wait
    while not {back, front} <= node.online and time.monotonic() < end:
        node.spin_for(0.1)
    missing = sorted({back, front} - node.online)
    if missing:
        raise TrialError(f'オンラインでないモジュールがあります: {missing} (オンライン: {sorted(node.online)})')


def check_neighbor(node, back, front):
    """奥の F 面に手前がいることを赤外線で確かめる."""
    node.spin_for(0.5)
    neighbor = node.f_neighbor(back)
    if neighbor != front:
        seen = '何も受けていません' if neighbor is None else f'ID{neighbor} を受けています'
        raise TrialError(f'奥 ID{back} の f 面の赤外線が ID{front} ではなく、{seen}。'
                         '奥と手前が逆でないか、揃った位置にあるか確認してください '
                         '(赤外線を使わないなら --no-ir-check)')


def run_trial(node, back, front, args, writer, trial):
    """1 試行. 測った値を表示して CSV に書く."""
    check_online(node, back, front, args)
    if not args.no_ir_check:
        check_neighbor(node, back, front)
    rotations = load_rotations(node, (back, front), args.calibration)

    def record(cycle, phase, label):
        m = measure(node, back, front, rotations, args)
        show(label, m)
        writer(trial=trial, back=back, front=front, cycle=cycle, phase=phase, m=m)
        return m

    print(f'試行 {trial}: 奥 ID{back} (駆動) / 手前 ID{front}  — Enter で脱力')
    record(0, 'start', '開始前      ')
    if args.dry_run:
        return
    differences = []
    for cycle in range(1, args.cycles + 1):
        move(node, back, UP * args.speed, args.up_time, '上げている')
        up = record(cycle, 'up', f'{cycle} 回目 上げ ')
        move(node, back, UP * args.speed, args.extra_time, '上げている')
        node.spin_for(0.3)
        move(node, back, -UP * args.speed, args.extra_time, '下げている')
        down = record(cycle, 'down', f'{cycle} 回目 下げ ')
        # 初めの位置へ。途切れていた赤外線が戻ったら、行き過ぎないようそこで止める
        move(node, back, -UP * args.speed, args.up_time, '下げている', time.time())
        node.spin_for(0.5)
        differences.append([up['plane_deg'] - down['plane_deg'],
                            up['lean_deg'] - down['lean_deg']])
        print(f'        差 (上げ - 下げ): 面内 {differences[-1][0]:+.2f}°  '
              f'前後 {differences[-1][1]:+.2f}°')
    d = np.array(differences)
    print(f'結果 奥 ID{back} / 手前 ID{front}: 差の平均 面内 {d[:, 0].mean():+.2f}° '
          f'({d[:, 0].min():+.2f}〜{d[:, 0].max():+.2f}), 前後 {d[:, 1].mean():+.2f}°, '
          f'{len(d)} 往復\n')


def parse_pair(text):
    """'4 2' か '4,2' を (奥, 手前) にする. 違う形なら ValueError."""
    back, front = (int(v) for v in text.replace(',', ' ').split())
    if back == front:
        raise ValueError('奥と手前が同じ ID です')
    return back, front


def ask_pair(node, previous):
    """次の (奥, 手前) を聞く. 終わるなら None."""
    again = f' / r = もう一度 {previous[0]} {previous[1]}' if previous else ''
    while True:
        answer = node.ask(f'奥(駆動) と 手前 の ID (例: 4 2{again} / q = 終わる) '
                          f'[オンライン {sorted(node.online)}]: ')
        if answer is None or answer.lower() == 'q':
            return None
        if answer.lower() == 'r' and previous:
            return previous
        if not answer:
            continue
        try:
            return parse_pair(answer)
        except ValueError:
            print('奥と手前の違う ID を 2 つ、空白で区切って入れてください')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--back', type=int, help='奥 (駆動する側) の ID。省くと聞く')
    parser.add_argument('--front', type=int, help='手前 (持ち上がる側) の ID。省くと聞く')
    parser.add_argument('--cycles', type=int, default=3, help='往復の回数 (既定: 3)')
    parser.add_argument('--speed', type=float, default=10.0, help='回転指令の大きさ (既定: 10。向きは自動)')
    parser.add_argument('--up-time', type=float, default=1.5,
                        help='測る高さまで上げる時間 [s] (既定: 1.5。速さ 10 で約 1/3 マス)')
    parser.add_argument('--extra-time', type=float, default=0.5,
                        help='[下げ] を測る前に、さらに上げて戻す時間 [s] (既定: 0.5)')
    parser.add_argument('--hold', type=float, default=3.0, help='止めておく時間 [s] (既定: 3)')
    parser.add_argument('--settle', type=float, default=1.0,
                        help='止めてから平均を始めるまでの時間 [s] (既定: 1)')
    parser.add_argument('--note', default='', help='CSV に残すメモ')
    parser.add_argument('--output', help='CSV の出力先')
    parser.add_argument('--calibration', default=CALIBRATION_FILE, help='IMU の較正の JSON')
    parser.add_argument('--no-ir-check', action='store_true',
                        help='始める前に、奥の f 面に手前がいることを赤外線で確かめない')
    parser.add_argument('--dry-run', action='store_true', help='較正も動作もせず、今の傾きだけ測る')
    parser.add_argument('--wait', type=float, default=10.0,
                        help='モジュールがオンラインになるのを待つ上限 [s] (既定: 10)')
    add_stall_arguments(parser)
    args = parser.parse_args()
    if (args.back is None) != (args.front is None):
        parser.error('--back と --front は両方指定してください')
    if args.back is not None and args.back == args.front:
        parser.error('奥と手前が同じ ID です')
    if args.cycles < 1 or min(args.speed, args.up_time, args.extra_time) <= 0:
        parser.error('--cycles, --speed, --up-time, --extra-time は正の値にしてください')
    if args.settle < 0 or args.hold - args.settle < 1.0:
        parser.error('--hold は --settle より 1 秒以上長くしてください')

    output = Path(args.output or os.path.expanduser(
        time.strftime('~/.ros/mocube/tilt_test/%Y%m%d_%H%M%S.csv')))
    values = ['plane_deg', 'lean_deg', 'back_plane_deg', 'back_lean_deg',
              'front_plane_deg', 'front_lean_deg', 'std_deg']
    settings = ['speed', 'up_time', 'extra_time', 'hold', 'settle', 'note']

    def writer(trial, back, front, cycle, phase, m):
        new = not output.exists()
        output.parent.mkdir(parents=True, exist_ok=True)
        with open(output, 'a', newline='', encoding='utf-8') as f:
            rows = csv.writer(f)
            if new:
                rows.writerow(['time', 'trial', 'back', 'front', 'cycle', 'phase',
                               *values, *settings])
            rows.writerow([f'{time.time():.3f}', trial, back, front, cycle, phase,
                           *(f'{m[k]:.4f}' for k in values),
                           *(getattr(args, k) for k in settings)])

    # rclpy に Ctrl+C を任せると先に通信を閉じられ、終わりに停止 (0) を送れない
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TiltTest(StallDetector(args.stall_current, args.stall_time))
    pair = (args.back, args.front) if args.back is not None else None
    holding = set()  # 止めて保持しているモジュール (終わるときに 0 を送り直す)
    trial = 0
    last = None
    try:
        node.spin_for(1.0, check_enter=False)
        while True:
            pair = pair or ask_pair(node, last)
            if pair is None:
                break
            last, pair = pair, None
            trial += 1
            try:
                if not args.dry_run:
                    check_online(node, *last, args)
                    calibrate_pair(node, *last, args)
                node.set_running(True)
                if not args.dry_run:
                    holding.add(last[0])
                run_trial(node, *last, args, writer, trial)
            except FreeRequested:
                node.free_all()
                holding.clear()  # 0 を送るとまた力が入るので、もう送らない
            except TrialError as error:
                node.get_logger().error(f'試行 {trial} をやめました: {error}')
            finally:
                node.set_running(False)
    except KeyboardInterrupt:
        pass
    finally:
        for module_id in holding:
            node.send(module_id, SERVO_F, 0.0)
        node.spin_for(FLUSH_WAIT, check_enter=False)
        if output.exists():
            print(f'\n結果: {output}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
