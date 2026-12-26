#!/usr/bin/env python3
r"""
1 台のモジュールを、隣り合う 2 台をまたぐように 1 マスだけ動かし、赤外線が反応したら止める (1 回だけ).

既定の並び (格子座標、f 面 = +x, r 面 = +y, u 面 = +z):
  ID1 (0,0,0) と ID2 (1,0,0) が x に並び、ID3 (0,1,0) が ID1 の r 側にいる。
  ID3 を +x へ 1 マス動かして ID2 の r 側 (1,1,0) に移す。動いている間 ID3 は ID1 と ID2 をまたぐ。
回すサーボと向きは mocube_planner の servo_commands で並びから決める (既定では ID1 と ID2 の r 面のサーボ)。
ID は実機と計画と同じ 1 始まり (servo_commands は計画と同じく ID1 を固定とみなす。state_estimator の原点は origin_id で、既定は ID3)。

動き (move_server の止め方と同じ 2 段):
  1. --speed の速さで --fast-time 秒動かす
  2. --slow の速さに落として、赤外線が反応するまで動かす (行き過ぎないように)
  速い間に反応したら、そこで止める。

「赤外線が反応した」とは、手で新しくできる接触の赤外線 (既定では ID2 の r 面が ID3 のビーコンを受ける) を
動かし始めてから受けたこと (始める前から受け続けていた場合は、GAP 秒以上途切れてから再び受けたこと)。
新しい接触が複数あるときは、どれか 1 つでも受けたら止める。
ゆっくりになってから --timeout 秒たっても反応しなければ止める。

device_manager が動いている状態で、ROS の環境を読み込んでから実行する:
  python3 scripts/straddle_move_test.py --dry-run     # 回すサーボと待つ赤外線を表示するだけ
  python3 scripts/straddle_move_test.py
  python3 scripts/straddle_move_test.py --layout 1:0,0,0 2:1,0,0 3:0,1,0 --mover 3 --step 1,0,0 \
      --speed 100 --fast-time 1.0 --slow 30 --timeout 10

--fast-time を指定しなければ、仮の速度係数 (speed_gain_mm) で 1 マスにかかる時間の 0.9 倍にする。
係数はまだ実機で測っていないので、まず --fast-time を短めに指定して様子を見るとよい。

指令は watchdog 付きで送り続ける (このスクリプトが止まってもファームが約 1 秒でサーボを止める)。
終了時 (Ctrl+C を含む) は回したサーボに 0 (停止) を送る。
実行中に Enter を押すと、オンラインの全モジュールの全サーボを脱力 (FREE) して終わる (0 は送らない)。
引っかかり検出は ir_return_test.py と同じ (--stall-current, --stall-time)。回しているどれかのサーボで
引っかかったら、すぐ全部止める。
"""

import argparse
import time

from ir_return_test import (
    add_stall_arguments, FLUSH_WAIT, FreeRequested, GAP, IrReturnTest, SEND_PERIOD, StallDetector)
from mocube_bridge.protocol import SERVO_MAX_DEG
from mocube_executor.move_runner import expected_receptions
from mocube_msgs.msg import ServoCommand, ServoCommands
from mocube_planner.commands import EDGE_LENGTH, servo_commands, SPEED_GAIN
from mocube_planner.model import add
import rclpy
from rclpy.signals import SignalHandlerOptions

FAST_TIME_RATIO = 0.9  # --fast-time を指定しないとき、1 マスにかかる時間に対する倍率


def parse_cell(text):
    """'1,0,0' -> (1, 0, 0)."""
    cell = tuple(int(v) for v in text.split(','))
    if len(cell) != 3:
        raise argparse.ArgumentTypeError(f'x,y,z の 3 つで書いてください: {text}')
    return cell


def parse_placement(text):
    """'2:0,1,0' -> (2, (0, 1, 0))."""
    module_id, cell = text.split(':')
    return int(module_id), parse_cell(cell)


class StraddleMoveTest(IrReturnTest):
    """複数のサーボをまとめて回し、それぞれの引っかかりを見る."""

    def __init__(self, stall_current, stall_time):
        super().__init__('straddle_move_test')
        self._stall_args = (stall_current, stall_time)
        self.detectors = {}  # (ID, サーボ) -> StallDetector

    def watch_all(self, keys):
        now = time.time()
        self.detectors = {key: StallDetector(*self._stall_args) for key in keys}
        for detector in self.detectors.values():
            detector.reset(now)

    def _on_currents(self, module):
        keys = [key for key in self.detectors if key[0] == module.id]
        if not keys:
            return
        if module.servo_currents_t <= 0.0 or \
                module.servo_currents_t == self._currents_t.get(module.id):
            return  # 同じ CUR (/modules は 100 Hz で同じ値を流し続ける)
        self._currents_t[module.id] = module.servo_currents_t
        for key in keys:
            if key[1] < len(module.servo_currents_signed):
                self.detectors[key].feed(
                    module.servo_currents_t, module.servo_currents_signed[key[1]])

    def stalled(self):
        return [key for key, detector in self.detectors.items() if detector.stalled]

    def peaks(self):
        return ', '.join(f'ID{m} サーボ{s} {d.peak:g}'
                         for (m, s), d in sorted(self.detectors.items()))

    def send_all(self, commands):
        """commands は {(ID, サーボ): 回転指令}. 0 は停止 (watchdog なし)."""
        msg = ServoCommands()
        for (module_id, servo), angle in sorted(commands.items()):
            msg.commands.append(ServoCommand(
                module_id=module_id, servo=servo, mode=ServoCommand.POSITION,
                angle=float(angle), watchdog=angle != 0.0))
        self._publisher.publish(msg)

    def stop_all(self, keys):
        self.send_all({key: 0.0 for key in keys})

    def received(self, expected, since):
        """expected の (受信 ID, 面, 送信元 ID) のどれかを since より後に受けたら、その内容を返す."""
        for receiver_id, face, sender_id, t in self.events:
            if t > since and (receiver_id, face, sender_id) in expected:
                return f'ID{receiver_id} の {face} 面が ID{sender_id} を受信'
        return None

    def receiving_now(self, expected):
        """expected のうち、今まさに受け続けているもの (最後の受信が GAP 秒以内)."""
        now = time.time()
        return sorted(key for key in expected if now - self._last.get(key, 0.0) < GAP)


def drive(node, commands, seconds, expected, since):
    """seconds 秒まで回し続ける. ('stall' | 'ir' | None, 内容) を返す. 'stall' ならもう止めてある."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        node.send_all(commands)
        node.spin_for(min(SEND_PERIOD, max(0.0, end - time.monotonic())))
        stalled = node.stalled()
        if stalled:
            node.stop_all(commands)
            return 'stall', f'|電流| が {node._stall_args[0]:g} 以上のまま続いた: {stalled}'
        reason = node.received(expected, since)
        if reason is not None:
            return 'ir', reason
    return None, None


def scaled(commands, speed):
    """いちばん大きい指令が speed になるよう、同じ比で変える."""
    largest = max(abs(a) for a in commands.values())
    return {key: angle * speed / largest for key, angle in commands.items()}


def run(node, fast, slow, expected, args):
    log = node.get_logger()
    node.watch_all(fast)
    since = time.time()

    log.info(f'{args.fast_time:.2f} 秒速く動かします: {fast}')
    kind, reason = drive(node, fast, args.fast_time, expected, since)
    if kind == 'stall':
        log.error(f'速く動かしている間に引っかかったので止めました ({reason}; 最大 |電流| {node.peaks()})')
        return
    if kind == 'ir':
        node.stop_all(fast)
        log.info(f'停止: {reason} (速く動かしている途中, {time.time() - since:.2f} 秒, '
                 f'最大 |電流| {node.peaks()})')
        return

    log.info(f'赤外線が反応するまでゆっくり動かします: {slow}')
    slow_since = time.time()
    kind, reason = drive(node, slow, args.timeout, expected, since)
    node.stop_all(slow)
    if kind == 'stall':
        log.error(f'ゆっくり動かしている間に引っかかったので止めました ({reason}; '
                  f'最大 |電流| {node.peaks()})')
    elif kind is None:
        log.error(f'ゆっくり {args.timeout:g} 秒たっても赤外線が反応しないので止めました '
                  f'(最大 |電流| {node.peaks()})')
    else:
        now = time.time()
        log.info(f'停止: {reason} ({now - since:.2f} 秒 = 速く {args.fast_time:.2f} 秒 + '
                 f'ゆっくり {now - slow_since:.2f} 秒, 最大 |電流| {node.peaks()})')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--layout', type=parse_placement, nargs='+',
                        default=[(1, (0, 0, 0)), (2, (1, 0, 0)), (3, (0, 1, 0))],
                        help='並び "ID:x,y,z" (既定: 1:0,0,0 2:1,0,0 3:0,1,0)')
    parser.add_argument('--mover', type=int, default=3, help='動かすモジュールの ID (既定: 3)')
    parser.add_argument('--step', type=parse_cell, default=(1, 0, 0),
                        help='動かす向き (1 マス、既定: 1,0,0)')
    parser.add_argument('--speed', type=float, default=100.0,
                        help='速く動かす間の回転指令の大きさ [deg] (既定: 100)')
    parser.add_argument('--fast-time', type=float, default=None,
                        help='速く動かす時間 [s] (既定: 仮の速度係数で 1 マスにかかる時間の 0.9 倍)')
    parser.add_argument('--slow', type=float, default=30.0,
                        help='そのあと赤外線を待つ間の回転指令の大きさ [deg] (既定: 30)')
    parser.add_argument('--timeout', type=float, default=10.0,
                        help='ゆっくり動かして赤外線を待つ上限 [s] (既定: 10)')
    parser.add_argument('--dry-run', action='store_true',
                        help='回すサーボと待つ赤外線を表示するだけで、動かさない')
    add_stall_arguments(parser)
    parser.add_argument('--wait', type=float, default=10.0,
                        help='開始前にモジュールがオンラインになるのを待つ上限 [s] (既定: 10)')
    args = parser.parse_args()

    before = dict(args.layout)
    if len(before) != len(args.layout):
        parser.error('--layout に同じ ID が 2 回あります')
    if args.mover not in before:
        parser.error(f'--mover {args.mover} が --layout にいません')
    if sorted(abs(v) for v in args.step) != [0, 0, 1]:
        parser.error('--step は 1 つの軸に沿った 1 マスにしてください (例: 1,0,0 / 0,-1,0)')
    if not 0.0 < args.slow <= args.speed <= SERVO_MAX_DEG:
        parser.error(f'0 < --slow <= --speed <= {SERVO_MAX_DEG} にしてください')
    after = {**before, args.mover: add(before[args.mover], args.step)}
    if after[args.mover] in before.values():
        parser.error(f'移動先 {after[args.mover]} にモジュールがいます')
    fast = servo_commands(before, args.mover, args.step, args.speed)
    if not fast:
        parser.error('動かすモジュールに、動く向きと平行に接している面がありません')
    slow = scaled(fast, args.slow)
    expected = expected_receptions(before, after)
    if args.fast_time is None:
        args.fast_time = FAST_TIME_RATIO * EDGE_LENGTH / (SPEED_GAIN * args.speed)

    print(f'ID{args.mover}: {before[args.mover]} -> {after[args.mover]}')
    print(f'速く {args.fast_time:.2f} 秒: ' + ', '.join(
        f'ID{m} サーボ{s} {a:+g}' for (m, s), a in sorted(fast.items())))
    print('そのあとゆっくり: ' + ', '.join(
        f'ID{m} サーボ{s} {a:+g}' for (m, s), a in sorted(slow.items())))
    print('待つ赤外線: ' + ', '.join(
        f'ID{r} の {f} 面が ID{s} を受信' for r, f, s in sorted(expected)))
    if not expected:
        parser.error('この手では新しい接触ができないので、赤外線で止められません')
    if args.dry_run:
        return

    # rclpy に Ctrl+C を任せると先に通信を閉じられ、終わりに停止 (0) を送れない
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StraddleMoveTest(args.stall_current, args.stall_time)
    log = node.get_logger()
    moved = False
    node.watch_enter()
    try:
        needed = {m for m, _ in fast} | {args.mover}
        end = time.monotonic() + args.wait
        while not needed <= node.online and time.monotonic() < end:
            node.spin_for(0.1)
        if not needed <= node.online:
            log.error(f'オンラインでないモジュールがあります: {sorted(needed - node.online)} '
                      '(device_manager が動いているか確認してください)')
            return
        # 開始前の受信を「最後の受信時刻」として覚えるため、少し /modules を受けておく
        node.spin_for(0.5)
        already = node.receiving_now(expected)
        if already:
            log.warn(f'動かす前から受けている赤外線があります: {already}。'
                     f'これは {GAP} 秒以上途切れてから受け直さないと反応とみなしません')
        moved = True
        run(node, fast, slow, expected, args)
    except FreeRequested:
        node.free_all()
        moved = False  # 0 (角度指令) を送るとまた力が入るので送らない
    except KeyboardInterrupt:
        pass
    finally:
        if moved:
            node.stop_all(fast)
        node.spin_for(FLUSH_WAIT, check_enter=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
