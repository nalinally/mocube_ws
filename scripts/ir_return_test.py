#!/usr/bin/env python3
"""
サーボを少し正回転させてから、赤外線が戻るまで負回転で戻す (1 回だけ).

既定では次の順に動かす:
  1. ID1 のサーボ 5 を 1 秒正回転 -> 赤外線が反応するまで負回転
  2. ID2 のサーボ 2 を 1 秒正回転 -> 赤外線が反応するまで負回転

「赤外線が反応した」とは、動かしているモジュールが関わる受信
(そのモジュールの受信器が受けた、または他のモジュールがそのモジュールのビーコンを受けた) が、
GAP 秒以上途切れたあとに再び入ったこと。正回転で一度ずれて受信が途切れ、戻って再び受かったところで止める。
--timeout 秒たっても反応しなければ止めて、残りのステップはやらずに終わる。

device_manager が動いている状態で、ROS の環境を読み込んでから実行する:
  python3 scripts/ir_return_test.py
  python3 scripts/ir_return_test.py --steps 1:5,2:2 --speed 100 --forward 1.0 --timeout 5.0

指令は watchdog 付きで送り続ける (このスクリプトが止まってもファームが約 1 秒でサーボを止める)。
終了時 (Ctrl+C を含む) は動かしたサーボに 0 (停止) を送る。
"""

import argparse
import time

from mocube_msgs.msg import Modules, ServoCommand, ServoCommands
import rclpy
from rclpy.node import Node

# 指令を送り直す周期 [s] (ファームの watchdog は約 1 秒)
SEND_PERIOD = 0.1
# ビーコンは 100 ms ごと。これ以上受信が空いたら「途切れた」とみなす [s]
GAP = 0.3
# 停止指令が DDS から出ていくのを待つ時間 [s]
FLUSH_WAIT = 0.3


def parse_steps(text):
    """'1:5,2:2' -> [(1, 5), (2, 2)]."""
    steps = []
    for item in text.split(','):
        module_id, servo = item.split(':')
        steps.append((int(module_id), int(servo)))
    return steps


class IrReturnTest(Node):

    def __init__(self):
        super().__init__('ir_return_test')
        self._publisher = self.create_publisher(ServoCommands, 'servo_commands', 10)
        self.create_subscription(Modules, 'modules', self._on_modules, 10)
        self.online = set()
        # (受信したモジュール ID, 面, 送信元 ID) -> 最後の受信時刻
        self._last = {}
        # 「途切れたあとに再び受信した」できごと: (受信した ID, 面, 送信元 ID, 時刻)
        self.events = []

    def _on_modules(self, msg):
        self.online = {m.id for m in msg.modules if m.online}
        for module in msg.modules:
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

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.01, max(0.0, end - time.monotonic())))


def ir_returned(node, module_id, since):
    """module_id が関わる受信が、since (UNIX time) より後に途切れたあと戻ったか."""
    for receiver_id, face, sender_id, t in node.events:
        if t > since and module_id in (receiver_id, sender_id):
            return f'ID{receiver_id} の {face} 面が ID{sender_id} を受信'
    return None


def run_step(node, module_id, servo, args):
    log = node.get_logger()

    log.info(f'ID{module_id} サーボ{servo}: {args.forward} 秒正回転 ({args.speed:+g})')
    end = time.monotonic() + args.forward
    while time.monotonic() < end:
        node.send(module_id, servo, args.speed)
        node.spin_for(min(SEND_PERIOD, end - time.monotonic()))

    log.info(f'ID{module_id} サーボ{servo}: 赤外線が反応するまで負回転 ({-args.speed:+g})')
    since = time.time()
    end = time.monotonic() + args.timeout
    reason = None
    while time.monotonic() < end and reason is None:
        node.send(module_id, servo, -args.speed)
        node.spin_for(SEND_PERIOD)
        reason = ir_returned(node, module_id, since)

    node.send(module_id, servo, 0.0)
    if reason is None:
        log.error(f'ID{module_id} サーボ{servo}: {args.timeout} 秒たっても赤外線が反応しないので止めました')
        return False
    log.info(f'ID{module_id} サーボ{servo}: 停止 ({reason}, 負回転 {time.time() - since:.2f} 秒)')
    return True


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--steps', type=parse_steps, default=parse_steps('1:5,2:2'),
                        help='動かす "ID:サーボ" の並び (既定: 1:5,2:2)')
    parser.add_argument('--speed', type=float, default=100.0, help='回転指令の大きさ [deg] (既定: 100)')
    parser.add_argument('--forward', type=float, default=1.0, help='正回転する時間 [s] (既定: 1.0)')
    parser.add_argument('--timeout', type=float, default=5.0,
                        help='負回転で赤外線を待つ上限 [s] (既定: 5.0)')
    parser.add_argument('--wait', type=float, default=10.0,
                        help='開始前にモジュールがオンラインになるのを待つ上限 [s] (既定: 10)')
    args = parser.parse_args()

    rclpy.init()
    node = IrReturnTest()
    log = node.get_logger()
    moved = []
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

        for module_id, servo in args.steps:
            moved.append((module_id, servo))
            if not run_step(node, module_id, servo, args):
                break
        else:
            log.info('すべて終わりました')
    except KeyboardInterrupt:
        pass
    finally:
        for module_id, servo in moved:
            node.send(module_id, servo, 0.0)
        node.spin_for(FLUSH_WAIT)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
