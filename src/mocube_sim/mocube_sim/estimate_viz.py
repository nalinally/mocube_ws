"""
estimate_viz ノード: 実機で、位置推定の結果を RViz 用のマーカーにする.

シミュレータでは module_sim が本当の位置と推定をまとめて描くが、実機には本当の位置が無い。
このノードは推定 (/module_states) だけから、module_sim と同じ見た目の立方体と ID を描く。

  購読: /module_states (ModuleStates)。localized のモジュールを推定の位置に描く
        /modules (Modules)。online でないモジュールを赤で描く。
          online だがまだ localized でない (原点のモジュールから赤外線でたどれていない) モジュールは、
          構造から離れた待機列に半透明の黄で描く (電源を入れたことが見えるように)
        /tf (TFMessage)。state_estimator が出す world -> mocube_<id> の回転 (IMU の傾き)
  推定の座標は原点のモジュールから見た位置なので、原点のモジュール自身が動く手では、床に対して止まっている側が
  止まって見えるように全体をずらして描く (mocube_estimator の ground.py)。RViz の原点は、始めに原点のモジュールがいた所
  パラメータ tilt: true なら立方体を IMU の傾きで傾けて描き、false (既定) なら傾けない。
        動いている間も ros2 param set /estimate_viz tilt true / false で切り替えられる
  出力: /estimate/markers (MarkerArray)
"""

from mocube_estimator.estimator import DEFAULT_ORIGIN_ID
from mocube_estimator.ground import GroundFrame
from mocube_msgs.msg import Modules, ModuleStates
from mocube_sim.markers import true_markers
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def estimate_velocities(previous, positions, dt):
    """前回と今回の位置 {ID: (x, y, z)} から速度を求める. 前回に無い ID や dt <= 0 は 0."""
    velocities = {}
    for module_id, position in positions.items():
        before = previous.get(module_id)
        if before is None or dt <= 0.0:
            velocities[module_id] = (0.0, 0.0, 0.0)
        else:
            velocities[module_id] = tuple((p - b) / dt for p, b in zip(position, before))
    return velocities


def parking_positions(module_ids, positions, edge_length):
    """
    位置の決まっていない module_ids を並べる待機列の位置 {ID: (x, y, z)} を返す.

    推定の位置 positions のどれよりも 2 マス以上 -y 側に、x 方向へ 1.5 マス間隔で並べる。
    """
    if not module_ids:
        return {}
    min_x = min((p[0] for p in positions.values()), default=0.0)
    min_y = min((p[1] for p in positions.values()), default=0.0)
    y = min_y - 2.0 * edge_length
    return {
        module_id: (min_x + 1.5 * edge_length * k, y, 0.0)
        for k, module_id in enumerate(sorted(module_ids))}


def tf_orientations(transforms, world_frame, frame_prefix):
    """TF のうち world_frame -> <frame_prefix><ID> の回転を {ID: Quaternion} で返す."""
    orientations = {}
    for transform in transforms:
        suffix = transform.child_frame_id.removeprefix(frame_prefix)
        if (transform.header.frame_id == world_frame
                and suffix != transform.child_frame_id and suffix.isdecimal()):
            orientations[int(suffix)] = transform.transform.rotation
    return orientations


class EstimateViz(Node):

    def __init__(self):
        super().__init__('estimate_viz')

        self._edge_length = self.declare_parameter('edge_length_mm', 113.1).value / 1000.0
        self._frame_id = self.declare_parameter('world_frame', 'world').value
        # 濃い灰色で描く原点のモジュール (state_estimator の origin_id と揃える)
        self._origin_id = self.declare_parameter('origin_id', DEFAULT_ORIGIN_ID).value

        # state_estimator の frame_prefix と揃える
        self._frame_prefix = self.declare_parameter('frame_prefix', 'mocube_').value
        self.declare_parameter('tilt', False)  # 描くたびに読むので、動かしたまま変えられる

        self._orientations = {}  # ID -> TF の回転
        self._offline = set()
        self._online = set()
        self._shown = set()      # 前回描いた ID (消えたものを DELETE するため)
        self._previous = {}      # 前回の位置
        self._previous_t = None
        self._ground = GroundFrame(self._edge_length)

        self._publisher = self.create_publisher(MarkerArray, 'estimate/markers', 10)
        self._modules_subscription = self.create_subscription(
            Modules, 'modules', self._on_modules, 10)
        self._states_subscription = self.create_subscription(
            ModuleStates, 'module_states', self._on_module_states, 10)
        self._tf_subscription = self.create_subscription(TFMessage, 'tf', self._on_tf, 10)

    def _on_modules(self, msg):
        self._offline = {m.id for m in msg.modules if not m.online}
        self._online = {m.id for m in msg.modules if m.online}

    def _on_tf(self, msg):
        self._orientations.update(
            tf_orientations(msg.transforms, self._frame_id, self._frame_prefix))

    def _on_module_states(self, msg):
        positions = {
            s.id: (s.position.x, s.position.y, s.position.z)
            for s in msg.modules if s.localized}
        offset = self._ground.update(positions)
        positions = {i: tuple(float(v) for v in p + offset) for i, p in positions.items()}
        dt = 0.0 if self._previous_t is None else msg.t - self._previous_t
        velocities = estimate_velocities(self._previous, positions, dt)
        self._previous = positions
        self._previous_t = msg.t

        parked = parking_positions(
            self._online - set(positions), positions, self._edge_length)
        shown = {**positions, **parked}

        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        markers.markers = true_markers(
            shown, velocities, self._edge_length, self._frame_id, stamp,
            offline=self._offline, ns='estimate', unplaced=set(parked), fixed_id=self._origin_id,
            orientations=self._orientations if self.get_parameter('tilt').value else None)
        # 描かなくなったモジュールは消す
        for module_id in self._shown - set(shown):
            for ns in ('estimate', 'id'):
                marker = Marker()
                marker.header.frame_id = self._frame_id
                marker.header.stamp = stamp
                marker.ns = ns
                marker.id = module_id
                marker.action = Marker.DELETE
                markers.markers.append(marker)
        self._shown = set(shown)
        self._publisher.publish(markers)


def main(args=None):
    rclpy.init(args=args)

    estimate_viz = EstimateViz()

    try:
        rclpy.spin(estimate_viz)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        estimate_viz.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
