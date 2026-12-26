#!/usr/bin/env python3
"""
サーボを少し正回転させてから、同じ時間だけ負回転で戻す (1 回だけ).

ir_return_test.py の、戻りの止め方を赤外線ではなく時間にした版。
既定では次の順に動かす:
  1. ID1 のサーボ 5 を 1 秒正回転 -> 1 秒負回転
  2. ID2 のサーボ 2 を 1 秒正回転 -> 1 秒負回転

止めるのには使わないが、負回転中に赤外線が反応したら (判定は ir_return_test.py と同じ)、
その時刻をログに出す。赤外線で止めた場合と比べるため。

device_manager が動いている状態で、ROS の環境を読み込んでから実行する:
  python3 scripts/timed_return_test.py
  python3 scripts/timed_return_test.py --steps 1:5,2:2 --speed 100 --forward 1.0 --backward 1.0 \
      --pause 2

指令は watchdog 付きで送り続ける (このスクリプトが止まってもファームが約 1 秒でサーボを止める)。
終了時 (Ctrl+C を含む) は動かしたサーボに 0 (停止) を送る。
実行中に Enter を押すと、オンラインの全モジュールの全サーボを脱力 (FREE) して終わる (0 は送らない)。

引っかかり検出は ir_return_test.py と同じ (--stall-current, --stall-time)。
引っかかったらすぐ止め、残りのステップはやらない。
"""

import argparse
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from ir_return_test import (
    add_stall_arguments, drive, FLUSH_WAIT, FreeRequested, IrReturnTest, log_stall, parse_steps,
    peak, StallDetector)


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
    kind, reason = drive(node, module_id, servo, -args.speed, args.backward)
    node.send(module_id, servo, 0.0)
    if kind == 'stall':
        log_stall(node, module_id, servo, '負回転', reason)
        return False

    first = None
    for receiver_id, face, sender_id, t in node.events:
        if t > since and module_id in (receiver_id, sender_id):
            first = (receiver_id, face, sender_id, t)
            break
    if first is None:
        log.info(f'ID{module_id} サーボ{servo}: 停止 (負回転中に赤外線の反応なし, {peak(node)})')
    else:
        receiver_id, face, sender_id, t = first
        log.info(f'ID{module_id} サーボ{servo}: 停止 (負回転 {t - since:.2f} 秒で '
                 f'ID{receiver_id} の {face} 面が ID{sender_id} を受信, {peak(node)})')
    return True


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--steps', type=parse_steps, default=parse_steps('1:5,2:2'),
                        help='動かす "ID:サーボ" の並び (既定: 1:5,2:2)')
    parser.add_argument('--speed', type=float, default=100.0, help='回転指令の大きさ [deg] (既定: 100)')
    parser.add_argument('--forward', type=float, default=1.0, help='正回転する時間 [s] (既定: 1.0)')
    parser.add_argument('--backward', type=float, default=None,
                        help='負回転する時間 [s] (既定: --forward と同じ)')
    parser.add_argument('--wait', type=float, default=10.0,
                        help='開始前にモジュールがオンラインになるのを待つ上限 [s] (既定: 10)')
    parser.add_argument('--pause', type=float, default=0.0,
                        help='ステップとステップの間に待つ時間 [s] (既定: 0)。待つ間も Enter で脱力できる')
    add_stall_arguments(parser)
    args = parser.parse_args()
    if args.backward is None:
        args.backward = args.forward

    # rclpy に Ctrl+C を任せると先に通信を閉じられ、終わりに停止 (0) を送れない
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = IrReturnTest('timed_return_test', StallDetector(args.stall_current, args.stall_time))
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
