"""
module_sim ノード: device_manager と実機のモジュールの代わりになるシミュレータ.

device_manager と同じトピックを使う。
  購読: /servo_commands (ServoCommands)
  出力: /modules (Modules)
camera が true なら、カメラの代わりに /vision/positions (VisionPositions) も出す。
これに加えて、デバッグ用に本当の位置を出す。
  出力: /sim/true_states (ModuleStates)。grid_* は最も近い格子点
  サービス: /sim/set_grid_positions (SetGridPositions)。モジュールを格子点へ置き直す
  出力: /sim/markers (MarkerArray)。RViz 用。本当の位置の立方体と、推定 (/module_states) の枠線

指令の検査とパケットへの変換は mocube_bridge の device_manager と同じ関数を使い、
パケットの解釈はファーム (ServoController) の写しで行う。
"""

import time

from geometry_msgs.msg import Point
from mocube_bridge.device_manager import to_servo_packet
from mocube_bridge.protocol import ProtocolError
from mocube_estimator.estimator import DEFAULT_ORIGIN_ID
from mocube_estimator.ground import GroundFrame
from mocube_msgs.msg import (
    IrReceiver, Module, Modules, ModuleState, ModuleStates, ServoCommands, VisionPosition,
    VisionPositions)
from mocube_msgs.srv import SetGridPositions
from mocube_planner.environment import load_environment
from mocube_sim.camera_sim import CameraSim
from mocube_sim.estimate_viz import estimate_velocities
from mocube_sim.markers import (
    environment_markers, estimate_markers, payload_markers, true_markers)
from mocube_sim.world import (
    load_environment_from_plan, load_layout, load_objects_from_plan, load_payload_from_plan,
    load_payload_goal, World)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray


class ModuleSim(Node):

    def __init__(self):
        super().__init__('module_sim')

        layout_file = self.declare_parameter('layout_file', '').value
        # 床に対して動かないモジュール (state_estimator の origin_id と揃える)。
        # 計画の JSON から読むときは、計画の ID1 (原点) をこの ID に付け替える
        origin_id = self.declare_parameter('origin_id', DEFAULT_ORIGIN_ID).value
        edge_length = self.declare_parameter('edge_length_mm', 113.1).value / 1000.0
        speed_gain = self.declare_parameter('speed_gain_mm', 2.5705).value / 1000.0
        ir_range = self.declare_parameter('ir_range', 0.1).value
        contact_tolerance = self.declare_parameter('contact_tolerance', 0.1).value
        snap_range = self.declare_parameter('snap_range', 0.1).value
        beacon_period = self.declare_parameter('beacon_period', 0.1).value
        heartbeat_period = self.declare_parameter('heartbeat_period', 1.0).value
        timeout = self.declare_parameter('timeout', 3.0).value
        watchdog = self.declare_parameter('watchdog', 1.0).value
        publish_period = self.declare_parameter('publish_period', 0.01).value
        true_state_period = self.declare_parameter('true_state_period', 0.05).value
        # 床・溝・障害物 (mocube_planner の environment の YAML)。空なら layout_file の計画の JSON にあれば使う
        environment_file = self.declare_parameter('environment_file', '').value
        up_speed_ratio = self.declare_parameter('up_speed_ratio', 1.0).value
        command_delay = self.declare_parameter('command_delay', 0.0).value
        # 赤外線を受けられない受信器 (例: ['4f', '1u'])
        dead_faces = self.declare_parameter('dead_faces', ['']).value
        camera = self.declare_parameter('camera', False).value
        self._frame_id = self.declare_parameter('world_frame', 'world').value
        self._edge_length = edge_length

        if not layout_file:
            raise ValueError('layout_file パラメータで初期配置を指定してください')
        layout = load_layout(layout_file, origin_id)
        environment = (load_environment(environment_file) if environment_file
                       else load_environment_from_plan(layout_file))
        # 世界は飛ばない時計で進め、メッセージには実機と同じ UNIX 時刻 (WSL では飛ぶことがある) を書く
        self._offset = time.time() - time.monotonic()
        self._stamps = {}  # (ID, 面) -> (世界の受信時刻, 書いた UNIX 時刻)
        self._world = World(
            layout, edge_length, speed_gain, self._now(),
            ir_range=ir_range, contact_tolerance=contact_tolerance,
            beacon_period=beacon_period, heartbeat_period=heartbeat_period,
            timeout=timeout, watchdog=watchdog, snap_range=snap_range, origin_id=origin_id,
            environment=environment, payload=load_payload_from_plan(layout_file),
            objects=[o['position'] for o in load_objects_from_plan(layout_file)],
            up_speed_ratio=up_speed_ratio, command_delay=command_delay,
            dead_faces=[(int(f[:-1]), f[-1]) for f in dead_faces if f])
        self._camera = CameraSim(self._world) if camera else None
        self._payload_goal = load_payload_goal(layout_file)
        self._environment_markers = (
            [] if environment is None else environment_markers(
                environment, layout.values(), edge_length, self._frame_id))
        self.get_logger().info(
            f'Simulating {len(layout)} modules from {layout_file} '
            f'(speed_gain_mm={speed_gain * 1000.0:g}, ir_range={ir_range:g}, '
            f'fixed ID {self._world.fixed_id}'
            + ('' if environment is None else ', with environment') + ')')

        self._servo_subscription = self.create_subscription(
            ServoCommands, 'servo_commands', self._on_servo_commands, 10)
        self._publisher = self.create_publisher(Modules, 'modules', 10)
        if self._camera:
            self._vision_publisher = self.create_publisher(
                VisionPositions, 'vision/positions', 10)
        self._true_publisher = self.create_publisher(ModuleStates, 'sim/true_states', 10)
        self._marker_publisher = self.create_publisher(MarkerArray, 'sim/markers', 10)
        # 推定の位置は表示にだけ使う (シミュレーションには使わない)
        self._estimates = {}
        # 環境が無いと本当の位置も原点のモジュールから見た位置なので、床に対する位置に直して描く
        self._ground = GroundFrame(edge_length) if environment is None else None
        self._drawn = (0.0, {})  # 前に描いた時刻と位置
        self._states_subscription = self.create_subscription(
            ModuleStates, 'module_states', self._on_module_states, 10)
        self._service = self.create_service(
            SetGridPositions, 'sim/set_grid_positions', self._on_set_grid_positions)
        self._timer = self.create_timer(publish_period, self._on_timer)
        self._true_timer = self.create_timer(true_state_period, self._on_true_timer)

    def _now(self):
        return time.monotonic() + self._offset

    def _stamp(self, key, t):
        """受信した時刻. 次に受けるまで、書く値を変えない."""
        if self._stamps.get(key, (None,))[0] != t:
            self._stamps[key] = (t, time.time() - (self._now() - t) if t > 0.0 else 0.0)
        return self._stamps[key][1]

    def _on_timer(self):
        self._world.advance(self._now())
        msg = Modules()
        msg.t = time.time()
        for module in self._world.modules.values():
            state = Module(
                id=module.id, mac=module.mac, addr='127.0.0.1',
                last_seen=float(module.last_seen), online=module.online)
            for face, (address, t) in module.receivers.items():
                state.receivers.append(IrReceiver(
                    face=face, address=int(address),
                    t=float(self._stamp((module.id, face), t))))
            msg.modules.append(state)
        self._publisher.publish(msg)
        for stamp, positions in self._camera.update() if self._camera else ():
            vision = VisionPositions(t=time.time() - (self._world.time - stamp))
            for module_id, place in sorted(positions.items()):
                item = VisionPosition(id=module_id, score=1.0)
                item.position.x, item.position.y, item.position.z = place
                vision.positions.append(item)
            self._vision_publisher.publish(vision)

    def _on_true_timer(self):
        msg = ModuleStates()
        msg.t = self._world.time
        grids = self._world.grid_positions()
        for module_id, position in sorted(self._world.positions().items()):
            grid = grids[module_id]
            msg.modules.append(ModuleState(
                id=module_id, localized=True,
                position=Point(x=float(position[0]), y=float(position[1]), z=float(position[2])),
                grid_x=grid[0], grid_y=grid[1], grid_z=grid[2], grid_t=msg.t))
        self._true_publisher.publish(msg)

        places = self._world.positions()
        if self._ground is not None:
            offset = self._ground.update(places)
            places = {i: p + offset for i, p in places.items()}
        before, drawn = self._drawn
        velocities = estimate_velocities(drawn, places, self._world.time - before)
        self._drawn = (self._world.time, places)
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        markers.markers = (
            true_markers(places, velocities, self._edge_length, self._frame_id, stamp,
                         fixed_id=self._world.fixed_id)
            + estimate_markers(
                self._shifted_estimates(places), self._edge_length, self._frame_id, stamp))
        for marker in self._environment_markers:
            marker.header.stamp = stamp
        markers.markers += self._environment_markers
        if self._world.payload is not None:
            markers.markers += payload_markers(
                self._world.payload_position(), self._payload_goal, self._edge_length,
                self._frame_id, stamp)
        self._marker_publisher.publish(markers)

    def _shifted_estimates(self, places):
        """
        推定 (原点のモジュールが原点の座標) を、原点のモジュールの本当の位置 (places) に合わせてずらす.

        原点のモジュールも床に対して動くことがあるので、そのままでは推定の枠線が本当の位置から離れる。
        """
        fixed = self._world.fixed_id
        if fixed not in self._estimates:
            return self._estimates
        true = places[fixed]
        offset = [t - e for t, e in zip(true, self._estimates[fixed])]
        return {i: tuple(p + o for p, o in zip(position, offset))
                for i, position in self._estimates.items()}

    def _on_module_states(self, msg):
        self._estimates = {
            s.id: (s.position.x, s.position.y, s.position.z)
            for s in msg.modules if s.localized}

    def _on_servo_commands(self, msg):
        # device_manager と同じく、受けた順にモジュールへ送る
        self._world.advance(self._now())
        for command in msg.commands:
            try:
                packet = to_servo_packet(command)
            except ProtocolError as e:
                self.get_logger().warning(
                    f'Bad servo command to module ID={command.module_id}: {e}')
                continue
            if not self._world.send(command.module_id, packet):
                self.get_logger().warning(f'Unknown module ID={command.module_id}')

    def _on_set_grid_positions(self, request, response):
        positions = {p.id: (p.x, p.y, p.z) for p in request.positions}
        try:
            self._world.advance(self._now())
            self._world.set_grid_positions(positions)
        except ValueError as e:
            response.success = False
            response.message = str(e)
            return response
        response.success = True
        response.message = f'placed {len(positions)} modules'
        self.get_logger().info(f'Placed modules: {positions}')
        return response


def main(args=None):
    rclpy.init(args=args)

    try:
        module_sim = ModuleSim()
    except (OSError, ValueError) as e:
        print(f'module_sim: {e}')
        rclpy.try_shutdown()
        raise SystemExit(1)

    try:
        rclpy.spin(module_sim)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        module_sim.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
