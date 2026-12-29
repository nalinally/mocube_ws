"""
計画を ROS を使わずに、シミュレータの時刻で速く通しで実行するコマンド (sim_offline).

module_sim (World)・state_estimator (Estimator)・move_server (MoveRunner)・plan_executor (assign_ids) と
同じ部品を 1 つのループでつなぐ。時刻は壁時計ではなく、dt ずつ進める仮の時刻なので、実時間より速く終わる。
ノードどうしの通信の遅れはない。最後に、本当の位置を計画の最後の位置 (環境があれば床に対する位置) と比べる。

  ros2 run mocube_sim sim_offline plan.json
"""

import argparse
import json
import sys

from mocube_bridge.device_manager import to_servo_packet
from mocube_estimator.estimator import DEFAULT_ORIGIN_ID, Estimator
from mocube_executor.move_runner import Move, MoveRunner, Observation, Status
from mocube_msgs.msg import ServoCommand
from mocube_planner.executor import assign_ids, before_step, load_plan
from mocube_sim.camera_sim import CameraSim
from mocube_sim.world import (
    load_environment_from_plan, load_layout, load_objects_from_plan, load_payload_from_plan,
    World)
import numpy as np

KEEPALIVE_S = 0.2  # move_server の keepalive_period


def to_packet(module, servo, angle):
    command = ServoCommand(module_id=module, servo=servo, mode=ServoCommand.POSITION,
                           angle=float(angle), watchdog=angle != 0.0)
    return to_servo_packet(command)


class OfflineRun:

    def __init__(self, plan_file, origin_id=DEFAULT_ORIGIN_ID, dt=0.02, ir_range=0.1,
                 snap_range=0.1, sim_speed_gain_mm=None, log=print, camera=None,
                 world_options=None, runner_options=None, up_speed_ratio=1.0):
        """
        計画の JSON を読み、シミュレータと推定と実行の部品を用意する.

        camera: カメラの測定を使うなら CameraSim の引数の dict (既定のままなら {})。None なら使わない
        world_options, runner_options: World と MoveRunner に足す引数
        up_speed_ratio: 推定と実行が使う、上向きの速さの比 (本当の比は world_options で与える)
        """
        with open(plan_file, encoding='utf-8') as f:
            raw = json.load(f)
        self.raw = raw
        self.plan = load_plan(raw)
        self.edge = self.plan['edge_length_mm'] / 1000.0
        gain = self.plan['speed_gain_mm'] / 1000.0
        sim_gain = gain if sim_speed_gain_mm is None else sim_speed_gain_mm / 1000.0
        self.dt = dt
        self.log = log
        self.time = 1_000_000.0
        layout = load_layout(plan_file, origin_id)
        self.world = World(
            layout, self.edge, sim_gain, self.time, ir_range=ir_range, snap_range=snap_range,
            origin_id=origin_id, environment=load_environment_from_plan(plan_file),
            payload=load_payload_from_plan(plan_file, origin_id),
            objects=[o['position'] for o in load_objects_from_plan(plan_file)],
            **(world_options or {}))
        self.camera = None if camera is None else CameraSim(self.world, **camera)
        self.runner_options = {'up_speed_ratio': up_speed_ratio, **(runner_options or {})}
        self.warnings = []
        self.estimator = Estimator(
            self.edge, gain, origin_id=origin_id, up_speed_ratio=up_speed_ratio)
        self._processed = {}

    def _tick(self, commands=()):
        for module, servo, angle in commands:
            self.world.send(module, to_packet(module, servo, angle))
            self.estimator.set_servo(module, servo, angle)
        self.time += self.dt
        self.world.advance(self.time)
        self.estimator.step(self.dt, self.time)
        for stamp, positions in self.camera.update() if self.camera else ():
            self.estimator.observe_vision(stamp, positions)
        self.estimator.update_modules((m.id, m.online) for m in self.world.modules.values())
        self.estimator.place_anchor(self.time)
        for module in self.world.modules.values():
            for face, (address, t) in module.receivers.items():
                if address < 0 or t <= self._processed.get((module.id, face), 0.0):
                    continue
                if self.estimator.observe(module.id, face, address, t):
                    self._processed[(module.id, face)] = t

    def _observation(self):
        return Observation(
            online={m.id for m in self.world.modules.values() if m.online},
            positions={m.id: tuple(m.position) for m in self.estimator.modules.values()
                       if m.localized},
            measured={i: tuple(t) for i, t in self.estimator.measured.items()},
            receptions={(m.id, face): (address, t)
                        for m in self.world.modules.values()
                        for face, (address, t) in m.receivers.items()})

    def run(self):
        """全部の手を実行し、(成功したか, メッセージ) を返す."""
        count = len(self.plan['initial'])
        for _ in range(int(30.0 / self.dt)):
            self._tick()
            observation = self._observation()
            if len(set(observation.positions) & observation.online) >= count:
                break
        try:
            plan = assign_ids(self.plan, self._observation().positions, self.edge, 0.01)
        except ValueError as error:
            return False, f'開始できません: {error}'
        self.start_time = self.time
        for index, step in enumerate(plan['steps']):
            move = Move(
                module=step['module'], before=before_step(plan, index),
                after=step['positions'],
                commands=[(c['module'], c['servo'], c['angle_deg']) for c in step['commands']],
                duration_s=step['duration_s'])
            runner = MoveRunner(move, self.edge, 0.01, 3.0, 30.0, **self.runner_options)
            last_keepalive = self.time
            while not runner.finished:
                commands = list(runner.update(self.time, self._observation()))
                # move_server と同じく、ウォッチドッグが切れないよう回している指令を送り直す
                if self.time - last_keepalive >= KEEPALIVE_S:
                    last_keepalive = self.time
                    commands += runner.active_commands
                self._tick(commands)
            self._tick(runner.stop())
            for note in runner.notes + [runner.warning] * bool(runner.warning):
                self.log(f'  {note}')
            if runner.warning:
                self.warnings.append((index, runner.warning))
            self.log(f"{index + 1}/{len(plan['steps'])}: {runner.status.value}")
            if runner.status != Status.DONE:
                return False, f'{index + 1} 手目: {runner.error}'
        self.end_time = self.time
        for _ in range(int(1.0 / self.dt)):
            self._tick()
        return True, ''

    def compare(self):
        """本当の位置と計画の最後の位置の比較: (形が一致したか, 格子点からの最大のずれ [m])."""
        last = self.raw['steps'][-1]
        expected = sorted(tuple(c) for c in last.get('world_positions', last['positions']).values())
        positions = self.world.positions()
        cells = sorted(tuple(int(v) for v in np.rint(p / self.edge)) for p in positions.values())
        error = max(
            float(np.linalg.norm(p - np.rint(p / self.edge) * self.edge))
            for p in positions.values())
        return cells == expected, error, cells, expected

    def misplaced_objects(self):
        """計画の最後の位置に無い物の [(名前, 本当の格子点, 計画の格子点), ...]."""
        found = []
        for thing, p, cell in zip(self.raw.get('objects', []), self.world.object_positions(),
                                  self.raw['steps'][-1].get('objects', [])):
            real = tuple(int(v) for v in np.rint(p / self.edge))
            if real != tuple(cell) or np.linalg.norm(p - np.array(cell) * self.edge) > 0.01:
                found.append((thing['name'], real, tuple(cell)))
        return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan', help='計画の JSON')
    parser.add_argument('--origin-id', type=int, default=DEFAULT_ORIGIN_ID)
    parser.add_argument('--ir-range', type=float, default=0.1)
    parser.add_argument('--sim-speed-gain-mm', type=float)
    parser.add_argument('--camera', action='store_true', help='カメラで測った位置を使う')
    parser.add_argument('--up-speed-ratio', type=float, default=1.0,
                        help='上向きに動くときの、本当の速さ / 指令どおりの速さ')
    parser.add_argument('--command-delay', type=float, default=0.0,
                        help='指令が動きに効くまでの遅れ [s]')
    parser.add_argument('-q', '--quiet', action='store_true')
    args = parser.parse_args()
    run = OfflineRun(args.plan, args.origin_id, ir_range=args.ir_range,
                     sim_speed_gain_mm=args.sim_speed_gain_mm,
                     camera={} if args.camera else None,
                     world_options={'up_speed_ratio': args.up_speed_ratio,
                                    'command_delay': args.command_delay},
                     log=(lambda m: None) if args.quiet else print)
    ok, message = run.run()
    match, error, cells, expected = run.compare()
    payload = run.world.payload
    extra = ''
    if payload is not None:
        extra = f', 物 {tuple(int(v) for v in np.rint(payload.position / run.edge))}'
        goal = run.raw.get('payload', {}).get('goal')
        if goal is not None:
            extra += f' (目標 {tuple(goal)})'
    misplaced = run.misplaced_objects()
    if run.world.objects:
        extra += f', 物 {len(run.world.objects)} 個 {"一致" if not misplaced else f"不一致 {misplaced}"}'
    if ok:
        # 手の列の最初の指令から最後の手が終わるまで (シミュレータの時刻)
        extra += f', 所要時間 {run.end_time - run.start_time:.1f} s'
    print(f'{args.plan}: 実行 {"成功" if ok else "失敗"} {message} / 形 {"一致" if match else "不一致"}, '
          f'格子点からのずれ 最大 {error * 1000:.1f} mm{extra}')
    if not match:
        print(f'  本当の位置 {cells}\n  計画       {expected}')
    sys.exit(0 if ok and match and not misplaced else 1)


if __name__ == '__main__':
    main()
