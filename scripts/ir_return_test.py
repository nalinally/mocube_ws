#!/usr/bin/env python3
"""
サーボを少し正回転させてから、赤外線が戻るまで負回転で戻す (1 回だけ).

戻りは 2 段: まず --backward 秒は同じ速さで戻し、そのあと --slow の速さに落として
赤外線が反応するまで戻す (行き過ぎないように)。速い戻りの間に反応したら、そこで止める。
既定では次の順に動かす:
  1. ID1 のサーボ 5 を 1 秒正回転 -> 0.9 秒負回転 -> ゆっくり (30) 赤外線が反応するまで負回転
  2. ID2 のサーボ 2 を同じように

「赤外線が反応した」とは、動かしているモジュールが関わる受信
(そのモジュールの受信器が受けた、または他のモジュールがそのモジュールのビーコンを受けた) が、
GAP 秒以上途切れたあとに再び入ったこと。正回転で一度ずれて受信が途切れ、戻って再び受かったところで止める。
--timeout 秒たっても反応しなければ止めて、残りのステップはやらずに終わる。

device_manager が動いている状態で、ROS の環境を読み込んでから実行する:
  python3 scripts/ir_return_test.py
  python3 scripts/ir_return_test.py --steps 1:5,2:2 --speed 100 --forward 1.0 --backward 0.9 \
      --slow 30 --timeout 5.0 --pause 2

指令は watchdog 付きで送り続ける (このスクリプトが止まってもファームが約 1 秒でサーボを止める)。
終了時 (Ctrl+C を含む) は動かしたサーボに 0 (停止) を送る。
実行中に Enter を押すと、オンラインの全モジュールの全サーボを脱力 (FREE) して終わる
(このときは 0 を送らない。0 は角度指令なので、また力が入ってしまう)。

引っかかり検出: 動かしているサーボの電流 (/modules の servo_currents_signed) の大きさが
--stall-current 以上のまま --stall-time 秒続いたら、引っかかったとみなしてすぐ止め、残りのステップはやらない
(押し続けてギアの歯を欠かないため)。電流制限 7 のとき、ふつうに動いている間は 5〜6 で、7 に触れても
1 サンプル (約 0.1 秒) だけだった。各動作のログに最大の |電流| を出すので、それを見てしきい値を決める。
--stall-current 0 で検出しない (いまは既定で検出しない。使うなら --stall-current 7 など)。
"""

import argparse
import math
import signal
import sys
import threading
import time

from mocube_msgs.msg import Modules, ServoCommand, ServoCommands
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

# 指令を送り直す周期 [s] (ファームの watchdog は約 1 秒)
SEND_PERIOD = 0.1
# ビーコンは 100 ms ごと。これ以上受信が空いたら「途切れた」とみなす [s]
GAP = 0.3
# 停止指令が DDS から出ていくのを待つ時間 [s]
FLUSH_WAIT = 0.3


class StallDetector:
    """|電流| が limit 以上のまま hold 秒続いたら、引っかかったとみなす (limit <= 0 なら検出しない)."""

    def __init__(self, limit, hold):
        self.limit = limit
        self.hold = hold
        self.reset(0.0)

    def reset(self, since):
        """since (UNIX time) より後の電流だけを見るようにして、数え直す."""
        self._since = since
        self._over_since = None
        self.peak = 0.0
        self.stalled = False

    def feed(self, t, current):
        """電流 1 サンプル (t は受けた時刻 [UNIX time]、読めなかったときは NaN)."""
        if t <= self._since or math.isnan(current):
            return
        self.peak = max(self.peak, abs(current))
        if self.limit <= 0 or abs(current) < self.limit:
            self._over_since = None
            return
        if self._over_since is None:
            self._over_since = t
        if t - self._over_since >= self.hold:
            self.stalled = True


def parse_steps(text):
    """'1:5,2:2' -> [(1, 5), (2, 2)]."""
    steps = []
    for item in text.split(','):
        module_id, servo = item.split(':')
        steps.append((int(module_id), int(servo)))
    return steps


class FreeRequested(Exception):
    """実行中に Enter が押された (全サーボを脱力して終わる)."""


class IrReturnTest(Node):

    def __init__(self, node_name='ir_return_test', stall=None):
        super().__init__(node_name)
        self.stall = stall or StallDetector(0, 0.0)
        # 引っかかりを見ているサーボ (モジュール ID, サーボ番号)
        self._watched = None
        self._currents_t = {}
        self._free_requested = threading.Event()
        # spin_once の途中で KeyboardInterrupt が出ると、そのあと spin できず停止 (0) を送れないことがある。
        # Ctrl+C では印をつけるだけにして、spin_for が spin の合間に出す
        self._interrupted = False
        signal.signal(signal.SIGINT, self._on_interrupt)
        self._publisher = self.create_publisher(ServoCommands, 'servo_commands', 10)
        self.create_subscription(Modules, 'modules', self._on_modules, 10)
        self.online = set()
        # (受信したモジュール ID, 面, 送信元 ID) -> 最後の受信時刻
        self._last = {}
        # 「途切れたあとに再び受信した」できごと: (受信した ID, 面, 送信元 ID, 時刻)
        self.events = []

    def _on_interrupt(self, signum, frame):
        self._interrupted = True

    def _on_modules(self, msg):
        self.online = {m.id for m in msg.modules if m.online}
        for module in msg.modules:
            self._on_currents(module)
            for receiver in module.receivers:
                if receiver.address < 0 or receiver.t <= 0.0:
                    continue
                key = (module.id, receiver.face, receiver.address)
                previous = self._last.get(key)
                if previous is not None and receiver.t <= previous:
                    continue  # 同じ受信 (/modules は 100 Hz で同じ値を流し続ける)
                self._last[key] = receiver.t
                if previous is None or receiver.t - previous >= GAP:
                    self.events.append((*key, receiver.t))

    def _on_currents(self, module):
        if self._watched is None or module.id != self._watched[0]:
            return
        if module.servo_currents_t <= 0.0 or \
                module.servo_currents_t == self._currents_t.get(module.id):
            return  # 同じ CUR (/modules は 100 Hz で同じ値を流し続ける)
        self._currents_t[module.id] = module.servo_currents_t
        servo = self._watched[1]
        if servo < len(module.servo_currents_signed):
            self.stall.feed(module.servo_currents_t, module.servo_currents_signed[servo])

    def watch(self, module_id, servo):
        """これから動かすサーボの引っかかり検出を始める (今より後の電流だけを見る)."""
        self._watched = (module_id, servo)
        self.stall.reset(time.time())

    def send(self, module_id, servo, angle):
        command = ServoCommand()
        command.module_id = module_id
        command.servo = servo
        command.mode = ServoCommand.POSITION
        command.watchdog = angle != 0.0
        command.angle = float(angle)
        msg = ServoCommands()
        msg.commands = [command]
        self._publisher.publish(msg)

    def spin_for(self, seconds, check_enter=True):
        """seconds 秒 spin する. check_enter なら、Enter が押されていたら FreeRequested を出す."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self._interrupted:
                self._interrupted = False
                raise KeyboardInterrupt()
            if check_enter and self._free_requested.is_set():
                raise FreeRequested()
            rclpy.spin_once(self, timeout_sec=min(0.01, max(0.0, end - time.monotonic())))

    def watch_enter(self):
        """Enter が押されたら FreeRequested を出すようにする (標準入力を別スレッドで読む)."""
        def read():
            # EOF (標準入力が /dev/null など) なら何もしない。1 行読めたら Enter とみなす
            if sys.stdin.readline():
                self._free_requested.set()
        threading.Thread(target=read, daemon=True).start()
        self.get_logger().info('Enter で全サーボを脱力して終わります')

    def free_all(self):
        """オンラインの全モジュールの全サーボを脱力する (UDP で落ちても効くよう 3 回送る)."""
        msg = ServoCommands()
        for module_id in sorted(self.online):
            command = ServoCommand()
            command.module_id = module_id
            command.servo = ServoCommand.ALL_SERVOS
            command.mode = ServoCommand.FREE
            msg.commands.append(command)
        for _ in range(3):
            self._publisher.publish(msg)
            end = time.monotonic() + 0.1
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.01)
        self.get_logger().warn(f'全サーボを脱力しました (ID {sorted(self.online)})')


def ir_returned(node, module_id, since):
    """module_id が関わる受信が、since (UNIX time) より後に途切れたあと戻ったか."""
    for receiver_id, face, sender_id, t in node.events:
        if t > since and module_id in (receiver_id, sender_id):
            return f'ID{receiver_id} の {face} 面が ID{sender_id} を受信'
    return None


def drive(node, module_id, servo, angle, seconds, ir_since=None):
    """
    seconds 秒まで angle で回し続ける. 止まった理由を (種類, 内容) で返す.

    種類は 'stall' (引っかかったのですぐ止めた)・'ir' (ir_since が与えられていて、
    赤外線が反応した。止めるのは呼んだ側)・None (seconds 秒たった)。
    """
    node.watch(module_id, servo)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        node.send(module_id, servo, angle)
        node.spin_for(min(SEND_PERIOD, max(0.0, end - time.monotonic())))
        if node.stall.stalled:
            node.send(module_id, servo, 0.0)
            return 'stall', (f'|電流| が {node.stall.limit:g} 以上のまま '
                             f'{node.stall.hold:g} 秒続いた')
        if ir_since is not None:
            reason = ir_returned(node, module_id, ir_since)
            if reason is not None:
                return 'ir', reason
    return None, None


def peak(node):
    """直前の動作の最大 |電流| (ログ用)."""
    return f'最大 |電流| {node.stall.peak:g}'


def log_stall(node, module_id, servo, what, reason):
    node.get_logger().error(
        f'ID{module_id} サーボ{servo}: {what}中に引っかかったので止めました '
        f'({reason}, {peak(node)})。残りのステップはやりません')


def run_step(node, module_id, servo, args):
    log = node.get_logger()

    log.info(f'ID{module_id} サーボ{servo}: {args.forward} 秒正回転 ({args.speed:+g})')
    kind, reason = drive(node, module_id, servo, args.speed, args.forward)
    if kind == 'stall':
        log_stall(node, module_id, servo, '正回転', reason)
        return False
    log.info(f'ID{module_id} サーボ{servo}: 正回転おわり ({peak(node)})')

    log.info(f'ID{module_id} サーボ{servo}: {args.backward} 秒負回転 ({-args.speed:+g})')
    since = time.time()
    kind, reason = drive(node, module_id, servo, -args.speed, args.backward, since)
    if kind == 'stall':
        log_stall(node, module_id, servo, '速い負回転', reason)
        return False
    if kind == 'ir':
        node.send(module_id, servo, 0.0)
        log.info(f'ID{module_id} サーボ{servo}: 停止 ({reason}, 速い負回転の途中, '
                 f'負回転 {time.time() - since:.2f} 秒, {peak(node)})')
        return True
    log.info(f'ID{module_id} サーボ{servo}: 速い負回転おわり ({peak(node)})')

    log.info(f'ID{module_id} サーボ{servo}: 赤外線が反応するまでゆっくり負回転 ({-args.slow:+g})')
    slow_since = time.time()
    kind, reason = drive(node, module_id, servo, -args.slow, args.timeout, since)
    node.send(module_id, servo, 0.0)
    if kind == 'stall':
        log_stall(node, module_id, servo, 'ゆっくりな負回転', reason)
        return False
    if kind is None:
        log.error(f'ID{module_id} サーボ{servo}: ゆっくり {args.timeout} 秒たっても'
                  f'赤外線が反応しないので止めました ({peak(node)})')
        return False
    now = time.time()
    log.info(f'ID{module_id} サーボ{servo}: 停止 ({reason}, 負回転 {now - since:.2f} 秒 '
             f'= 速く {args.backward} 秒 + ゆっくり {now - slow_since:.2f} 秒, {peak(node)})')
    return True


def add_stall_arguments(parser):
    parser.add_argument('--stall-current', type=float, default=0.0,
                        help='引っかかりとみなす |電流| (servo_currents_signed、1 ≒ 0.1 A)。'
                             '0 で検出しない (既定: 0 = いったん検出しない。前は 7)')
    parser.add_argument('--stall-time', type=float, default=0.3,
                        help='その電流が何秒続いたら引っかかりとみなすか [s] (既定: 0.3)')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--steps', type=parse_steps, default=parse_steps('1:5,2:2'),
                        help='動かす "ID:サーボ" の並び (既定: 1:5,2:2)')
    parser.add_argument('--speed', type=float, default=100.0, help='回転指令の大きさ [deg] (既定: 100)')
    parser.add_argument('--forward', type=float, default=1.0, help='正回転する時間 [s] (既定: 1.0)')
    parser.add_argument('--backward', type=float, default=0.9,
                        help='--speed のまま負回転する時間 [s] (既定: 0.9)')
    parser.add_argument('--slow', type=float, default=30.0,
                        help='そのあと赤外線を待つ間のゆっくりな回転指令の大きさ [deg] (既定: 30)')
    parser.add_argument('--timeout', type=float, default=5.0,
                        help='ゆっくりな負回転で赤外線を待つ上限 [s] (既定: 5.0)')
    parser.add_argument('--pause', type=float, default=0.0,
                        help='ステップとステップの間に待つ時間 [s] (既定: 0)。待つ間も Enter で脱力できる')
    add_stall_arguments(parser)
    parser.add_argument('--wait', type=float, default=10.0,
                        help='開始前にモジュールがオンラインになるのを待つ上限 [s] (既定: 10)')
    args = parser.parse_args()

    # rclpy に Ctrl+C を任せると先に通信を閉じられ、終わりに停止 (0) を送れない
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IrReturnTest(stall=StallDetector(args.stall_current, args.stall_time))
    log = node.get_logger()
    moved = []
    node.watch_enter()
    try:
        needed = {module_id for module_id, _ in args.steps}
        end = time.monotonic() + args.wait
        while not needed <= node.online and time.monotonic() < end:
            node.spin_for(0.1)
        if not needed <= node.online:
            log.error(f'オンラインでないモジュールがあります: {sorted(needed - node.online)} '
                      '(device_manager が動いているか確認してください)')
            return
        # 開始前の受信を「最後の受信時刻」として覚えるため、少し /modules を受けておく
        node.spin_for(0.5)

        for i, (module_id, servo) in enumerate(args.steps):
            if i > 0 and args.pause > 0:
                log.info(f'次のステップまで {args.pause:g} 秒待ちます')
                node.spin_for(args.pause)
            moved.append((module_id, servo))
            if not run_step(node, module_id, servo, args):
                break
        else:
            log.info('すべて終わりました')
    except FreeRequested:
        node.free_all()
        moved = []  # 0 (角度指令) を送るとまた力が入るので送らない
    except KeyboardInterrupt:
        pass
    finally:
        for module_id, servo in moved:
            node.send(module_id, servo, 0.0)
        node.spin_for(FLUSH_WAIT, check_enter=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
