"""
シミュレータの本体: モジュールの本当の位置、ファーム、赤外線、device_manager の台帳.

ROS に依存しないので単体テストできる。ノードは module_sim.py。

- 動き: サーボの回転指令から、位置推定 (mocube_estimator) と同じ理想モデルで本当の位置を進める。
  速度係数 speed_gain は推定とは別に与える (推定の値とずらして行き過ぎや手前止まりを試せる)
- 止まったときのそろい: 止まっているモジュールが格子点から snap_range (一辺に対する割合) 以内に
  いれば、その格子点に寄せる。実機で面どうしがかみ合ってそろう動きのまね (確かめていない)。
  寄せないと、赤外線で推定は格子点に戻るのに本当の位置は手前のままで、ずれが手ごとにたまる
- 環境 (environment を渡したとき): 床・溝・障害物 (mocube_planner の Environment、マス単位) の中で動かす。
  理想モデルの相対的な速度に、全体で同じ速度を足して床に対する速度にする。足す速度は
  mocube_planner の terrain と同じ決まりで選ぶ: 床・障害物に載っているモジュールが多い組
  (同じなら台数の多い組) が止まる。その組が止まると床・障害物にめり込むなら次の組を止める。
  どれでもめり込むなら全員止まる (サーボが空回りする)。載っているモジュールが 1 台もなければ、
  全体をまとめて落とす (倒れる・片持ちで剥がれる、は扱わない)
- 物 (payload を渡したとき): 1 マスの箱。mocube_planner の terrain.move_payload と同じ決まりで動かす:
  向かい合う 2 台に x か y の向きで挟まれていてその 2 台が同じ速さなら一緒に動き、そうでなければ
  下にあるもの (モジュールか床・障害物) と一緒に動き、どれでもなければ落ちる。
  モジュールは物にめり込めず、物も床・障害物とモジュールにめり込めない (めり込むなら、止める組を替える)
- 複数の物 (objects を渡したとき): 決まりは mocube_planner の terrain.move_objects と同じ。payload の決まりに加えて、
  止まっている物に水平に動くモジュールが当たると、物は押されて一緒に動く (挟まれて浮いている物は押せない)。
  物の上にも載る
- 赤外線: 各モジュールが beacon_period ごとに自分の ID を送る。向かい合う面の中心の
  面内のずれが ir_range (一辺に対する割合) 以内なら、負の側のモジュールの u / r / f 面が受ける
- 台帳: device_manager と同じく、受けた時刻を受信器ごとに上書きするだけで消さない。
  HEARTBEAT は heartbeat_period ごとに届き、timeout 秒途絶えると offline
"""

from dataclasses import dataclass, field
import json

from mocube_estimator.estimator import DEFAULT_ORIGIN_ID, Estimator, parse_grid_positions
from mocube_estimator.geometry import FACES, POSITIVE_FACE
from mocube_planner.environment import Environment
from mocube_sim.firmware import ServoFirmware, WATCHDOG_S
import numpy as np
import yaml

RECEIVER_FACES = FACES[:3]  # u, r, f (受信チャンネル 0, 1, 2)
NO_NEIGHBOR = -1            # mocube_bridge の device_registry と同じ


def make_mac(module_id):
    """シミュレータのモジュールの MAC (ローカル管理アドレス). 実機と重ならない."""
    return f'02:00:00:00:{(module_id >> 8) & 0xFF:02X}:{module_id & 0xFF:02X}'


PLAN_ORIGIN_ID = 1  # 計画で原点に固定のモジュール (mocube_planner の STATIC_ID)


def relabel_origin(layout, origin_id, plan_origin_id=PLAN_ORIGIN_ID):
    """
    計画の初期配置で原点のモジュール (plan_origin_id) が origin_id になるよう ID を付け替える.

    origin_id もいれば 2 台の ID を入れ替え、いなければ plan_origin_id を origin_id に改める。
    """
    if origin_id == plan_origin_id or plan_origin_id not in layout:
        return dict(layout)
    relabeled = dict(layout)
    relabeled[origin_id] = layout[plan_origin_id]
    if origin_id in layout:
        relabeled[plan_origin_id] = layout[origin_id]
    else:
        del relabeled[plan_origin_id]
    return relabeled


def load_environment_from_plan(path):
    """計画の JSON に 'environment' があれば Environment を返す. なければ None."""
    if not str(path).endswith('.json'):
        return None
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    if isinstance(data, dict) and 'environment' in data:
        return Environment.from_dict(data['environment'])
    return None


def load_payload_from_plan(path, origin_id=PLAN_ORIGIN_ID):
    """計画の JSON に 'payload' があれば物の初めの格子座標を返す. なければ None."""
    if not str(path).endswith('.json'):
        return None
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    if isinstance(data, dict) and 'payload' in data:
        return tuple(int(v) for v in data['payload']['position'])
    return None


def load_payload_goal(path):
    """計画の JSON の物を運ぶ先の格子座標 (なければ None)."""
    if not str(path).endswith('.json'):
        return None
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    goal = data.get('payload', {}).get('goal') if isinstance(data, dict) else None
    return None if goal is None else tuple(int(v) for v in goal)


@dataclass
class SimPayload:
    """物 (1 マスの箱). 位置は中心 [m]."""

    position: np.ndarray
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    pushable: bool = False
    hanging: bool = False  # 挟まれているだけで、下に支えが無い (押せない)


def load_objects_from_plan(path):
    """計画の JSON の 'objects' (名前・初めの格子座標・運ぶ先) を返す. なければ空."""
    if not str(path).endswith('.json'):
        return []
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    return data.get('objects', []) if isinstance(data, dict) else []


def load_layout(path, origin_id=PLAN_ORIGIN_ID):
    """
    初期配置を読む. {ID: (x, y, z)} を返す.

    YAML の {ID: [x, y, z]} (state_estimator の initial_positions_file と同じ形) は書いたまま、
    plan で作った計画の JSON (initial を使う) は、計画の ID1 (原点) が origin_id になるよう付け替える。
    """
    with open(path, encoding='utf-8') as f:
        if path.endswith('.json'):
            data = json.load(f)
            if isinstance(data, dict) and 'initial' in data:
                data = data['initial']
            return relabel_origin(parse_grid_positions(data), origin_id)
        data = yaml.safe_load(f)
    return parse_grid_positions(data)


@dataclass
class SimModule:
    """1 モジュール分の、モジュール側と device_manager 側の状態."""

    id: int  # noqa: A003  (Module.msg に合わせる)
    mac: str
    firmware: ServoFirmware
    next_heartbeat: float
    next_beacon: float
    last_seen: float
    online: bool = False
    # face -> [相手の address, 受信時刻]。device_registry と同じく一度入った値は消えない
    receivers: dict = field(
        default_factory=lambda: {face: [NO_NEIGHBOR, 0.0] for face in RECEIVER_FACES})


class World:

    def __init__(self, layout, edge_length, speed_gain, start,
                 ir_range=0.1, contact_tolerance=0.1, beacon_period=0.1,
                 heartbeat_period=1.0, timeout=3.0, watchdog=WATCHDOG_S, snap_range=0.1,
                 origin_id=DEFAULT_ORIGIN_ID, environment=None, fall_speed=0.5, payload=None,
                 objects=(), up_speed_ratio=1.0, command_delay=0.0, dead_faces=(), jam=None):
        """
        パラメータ.

        layout: {ID: (x, y, z)} の初期の格子座標
        edge_length: 一辺 [m]
        speed_gain: 回転指令 1 deg あたりの本当の相対移動速度 [m/s]
        start: 開始時刻 [s] (UNIX time)
        snap_range: 止まったモジュールを格子点に寄せる距離 (一辺に対する割合)。0 なら寄せない
        origin_id: 床に対して動かないモジュール (state_estimator の origin_id と同じ)。
            environment を渡したときは、動き出す前の表示の基準にだけ使う
        environment: mocube_planner の Environment (床・溝・障害物)。None なら今までどおり origin_id を固定
        fall_speed: 支えが無いときに落ちる速さ [m/s]
        payload: 物の初めの格子座標 (None なら物は無い)。物があれば environment が無くても無限の床を置く
        objects: 複数の物の初めの格子座標の並び (押して動かせる)。payload とは一緒に使わない
        up_speed_ratio: 上向きに動くときの、本当の速さ / 指令どおりの速さ (環境の中では使わない)
        command_delay: 指令が動きに効くまでの遅れ [s]
        dead_faces: 赤外線を受けられない受信器 [(ID, 面), ...]
        jam: 引っかかり (ID, 軸 0..2, 座標 [マス])。このモジュールは、その軸の座標を越えて増えない
            (環境の中では使わない)
        """
        self.edge_length = edge_length
        self.ir_range = ir_range
        self.snap_range = snap_range
        self.beacon_period = beacon_period
        self.heartbeat_period = heartbeat_period
        self.timeout = timeout
        self.time = start
        if payload is not None and objects:
            raise ValueError('payload and objects cannot be used together')
        if (payload is not None or objects) and environment is None:
            environment = Environment()
        self.environment = environment
        self.fall_speed = fall_speed
        self.payload = (None if payload is None
                        else SimPayload(np.array(payload, dtype=float) * edge_length))
        self.objects = [SimPayload(np.array(o, dtype=float) * edge_length, pushable=True)
                        for o in objects]
        self._velocities = {}

        # 動きの計算は推定と同じ理想モデル。物理側のモジュールは常に電源が入っている
        self._physics = Estimator(
            edge_length, speed_gain, 0.0, contact_tolerance, origin_id=origin_id,
            up_speed_ratio=up_speed_ratio)
        self.command_delay = command_delay
        self.dead_faces = set(dead_faces)
        self.jam = jam
        self._pending = []  # まだ効いていない指令 [(時刻, {ID: 指令})]
        self._physics.update_modules([(module_id, True) for module_id in layout])
        self._physics.set_grid_positions(layout, start)
        # 床に対して動かないモジュール。origin_id がいれば origin_id、いなければ最小の ID (state_estimator と同じ)
        self._physics.anchor_id = origin_id if origin_id in layout else min(layout)
        self.fixed_id = self._physics.anchor_id

        self.modules = {}
        for k, module_id in enumerate(sorted(layout)):
            # 実機と同じく、送る時刻はモジュールごとにずれている
            self.modules[module_id] = SimModule(
                id=module_id,
                mac=make_mac(module_id),
                firmware=ServoFirmware(watchdog),
                next_heartbeat=start + (0.137 * k) % heartbeat_period,
                next_beacon=start + (0.0137 * k) % beacon_period,
                last_seen=start,
            )

    # ------------------------------------------------------------
    # 入力
    # ------------------------------------------------------------

    def send(self, module_id, packet):
        """PC からモジュールへパケットを送る. そのモジュールがいなければ False."""
        module = self.modules.get(module_id)
        if module is None:
            return False
        module.firmware.handle_packet(packet, self.time)
        return True

    def set_grid_positions(self, positions):
        """{ID: (x, y, z)} のモジュールを格子点へ置き直す (サーボの指令はそのまま)."""
        unknown = [module_id for module_id in positions if module_id not in self.modules]
        if unknown:
            raise ValueError(f'unknown module ID: {unknown}')
        self._physics.set_grid_positions(positions, self.time)

    # ------------------------------------------------------------
    # 時間を進める
    # ------------------------------------------------------------

    def advance(self, now):
        """時刻 now [s] まで進める."""
        dt = now - self.time
        if dt <= 0.0:
            return
        for module in self.modules.values():
            module.firmware.update(now)
        self._pending.append((now, {m.id: list(m.firmware.angles) for m in self.modules.values()}))
        while self._pending and self._pending[0][0] <= now - self.command_delay + 1e-9:
            for module_id, angles in self._pending.pop(0)[1].items():
                self._physics.modules[module_id].commands = angles
        if self.environment is None:
            self._velocities = self._physics.velocities()
            before = self.positions()
            self._physics.step(dt)
            if self._jammed(before):
                for module_id, position in before.items():
                    self._physics.modules[module_id].position = position
        else:
            self._step_in_environment(dt)
        self._snap_stopped()
        self.time = now

        for module in self.modules.values():
            if module.next_heartbeat <= now:
                module.last_seen = now
                module.online = True
                module.next_heartbeat = self._next(
                    module.next_heartbeat, self.heartbeat_period, now)
            if now - module.last_seen > self.timeout:
                module.online = False

        senders = set()
        for module in self.modules.values():
            if module.next_beacon <= now:
                senders.add(module.id)
                module.next_beacon = self._next(module.next_beacon, self.beacon_period, now)
        if senders:
            self._receive_beacons(senders, now)

    def _jammed(self, before):
        if self.jam is None:
            return False
        module_id, axis, limit = self.jam
        place = self._physics.modules[module_id].position[axis]
        return before[module_id][axis] < place and place > limit * self.edge_length

    def _snap_stopped(self):
        """止まっていて格子点に近いモジュールを、その格子点に寄せる."""
        if self.snap_range <= 0.0:
            return
        limit = self.snap_range * self.edge_length
        for module_id, velocity in self._velocities.items():
            if np.any(np.abs(velocity) > 1e-9):
                continue
            module = self._physics.modules[module_id]
            grid = np.rint(module.position / self.edge_length) * self.edge_length
            if np.all(np.abs(module.position - grid) <= limit):
                module.position = grid
        for item in self._items():
            if np.any(np.abs(item.velocity) > 1e-9):
                continue
            grid = np.rint(item.position / self.edge_length) * self.edge_length
            if np.all(np.abs(item.position - grid) <= limit):
                item.position = grid

    # ------------------------------------------------------------
    # 環境
    # ------------------------------------------------------------

    def _cells(self, position):
        return position / self.edge_length

    def _supported(self, positions):
        return {i for i, p in positions.items() if self.environment.supported(self._cells(p))}

    def _support_area(self, position):
        """モジュールが床・障害物に載っている面積 (底面に対する割合)."""
        return sum((x1 - x0) * (y1 - y0)
                   for x0, y0, x1, y1 in self.environment.support_rects(self._cells(position)))

    def _penetrates(self, positions):
        return any(self.environment.penetrates(self._cells(p)) for p in positions.values())

    def _step_in_environment(self, dt):
        """相対的な速度に全体の速度を足して床に対して動かし、ぶつかるなら別の組を止める."""
        positions = self.positions()
        relative = self._physics.velocities()
        supported = self._supported(positions)
        if not supported:
            self._fall(positions, dt)
            self._move_items(self._item_velocities(self.positions(), self._velocities), dt)
            return
        # 同じ速度で動く組に分け、止める順に並べる (載っている面積の合計、台数の多い順。
        # 同じなら fixed_id の組を先に)。面積で比べるのは、段の角に少し載っただけで止まる組が入れ替わらないため。
        # 格子点では面積の合計は載っている台数と同じなので、terrain の決まりと一致する
        area = {i: self._support_area(p) for i, p in positions.items()}
        groups = {}
        for module_id, velocity in relative.items():
            groups.setdefault(tuple(np.round(velocity, 9)), []).append(module_id)
        order = sorted(
            groups.values(),
            key=lambda ids: (-round(sum(area[i] for i in ids), 6), -len(ids),
                             self.fixed_id not in ids))
        for ids in order:
            base = relative[ids[0]]
            velocities = {i: v - base for i, v in relative.items()}
            moved = {i: positions[i] + velocities[i] * dt for i in positions}
            if self._penetrates(moved):
                continue
            item_velocities = self._item_velocities(positions, velocities)
            if self._items_collide(moved, item_velocities, dt):
                continue
            self._apply(moved, velocities)
            self._move_items(item_velocities, dt)
            return
        self._velocities = {i: np.zeros(3) for i in positions}
        self._move_items(self._item_velocities(positions, self._velocities), dt)

    # ---- 物 ----

    TOUCH = 0.02  # 接している (挟んでいる・載っている) とみなすすき間 (一辺に対する割合)

    def _items(self):
        """動かす物の並び (payload があれば payload だけ、なければ objects)."""
        return self.objects if self.payload is None else [self.payload]

    def _item_velocities(self, positions, velocities):
        """物の速度の並び. 落ちる物は下向きの fall_speed."""
        items = self._items()
        found = [None] * len(items)
        for k in sorted(range(len(items)), key=lambda k: items[k].position[2]):
            found[k] = self._carried_velocity(items, k, found, positions, velocities)
        for k, item in enumerate(items):
            if item.pushable and not item.hanging and not np.any(np.abs(found[k]) > 1e-9):
                found[k] = self._pushed_velocity(item, positions, velocities)
        return found

    def _pushed_velocity(self, item, positions, velocities):
        """止まっている物を、水平に動くモジュールが押す速度. 押されなければ 0."""
        edge = self.edge_length
        for i, q in positions.items():
            v = velocities[i]
            if abs(v[2]) > 1e-9 or not np.any(np.abs(v) > 1e-9):
                continue
            axis = int(np.argmax(np.abs(v)))
            d = item.position - q
            gap = d[axis] * np.sign(v[axis]) - edge
            others = [k for k in range(3) if k != axis]
            if (-self.TOUCH * edge <= gap <= 1e-6 * edge
                    and all(abs(d[k]) < edge * 0.5 for k in others)):
                return v.copy()
        return np.zeros(3)

    def _carried_velocity(self, items, index, found, positions, velocities):
        """挟まれている・載っている物の速度. どちらでもなければ落ちる速度."""
        p = items[index].position
        items[index].hanging = False
        edge = self.edge_length
        touch = self.TOUCH * edge
        held = False  # 止まっている 2 台に挟まれている (下に支えが無くても落ちない)
        for axis in (0, 1):
            others = [k for k in range(3) if k != axis]
            sides = {1: [], -1: []}
            for i, q in positions.items():
                d = q - p
                if (abs(abs(d[axis]) - edge) <= touch
                        and all(abs(d[k]) < edge * 0.5 for k in others)):
                    sides[1 if d[axis] > 0 else -1].append(i)
            for a in sides[1]:
                for b in sides[-1]:
                    if np.allclose(velocities[a], velocities[b], atol=1e-9):
                        if (not items[index].pushable
                                or np.any(np.abs(velocities[a]) > 1e-9)):
                            return velocities[a].copy()
                        held = True
        best, overlap = None, 0.0
        for i, q in positions.items():
            d = q - p
            if abs(d[2] + edge) <= touch and abs(d[0]) < edge and abs(d[1]) < edge:
                area = (edge - abs(d[0])) * (edge - abs(d[1]))
                if area > overlap:
                    best, overlap = velocities[i], area
        if best is not None:
            return best.copy()
        if self.environment.supported(p / edge):
            return np.zeros(3)
        for k, other in enumerate(items):
            d = other.position - p
            if (k != index and found[k] is not None and abs(d[2] + edge) <= touch
                    and abs(d[0]) < edge * 0.5 and abs(d[1]) < edge * 0.5):
                return found[k].copy()
        items[index].hanging = held
        return np.array([0.0, 0.0, 0.0 if held else -self.fall_speed])

    def _falling(self, velocity):
        return velocity[2] == -self.fall_speed and not np.any(velocity[:2])

    def _items_collide(self, moved, velocities, dt):
        """物を velocities で動かすと、床・障害物かモジュールかほかの物にめり込むか."""
        limit = self.edge_length * (1.0 - 1e-6)
        ends = [None if self._falling(v) else item.position + v * dt
                for item, v in zip(self._items(), velocities)]
        for k, p in enumerate(ends):
            if p is None:
                continue  # 落ちるときは _move_items が止まる位置まで落とす
            if self.environment.penetrates(p / self.edge_length):
                return True
            if any(np.all(np.abs(q - p) < limit) for q in moved.values()):
                return True
            if any(q is not None and np.all(np.abs(q - p) < limit) for q in ends[:k]):
                return True
        return False

    def _move_items(self, velocities, dt):
        for item, velocity in zip(self._items(), velocities):
            if not self._falling(velocity):
                item.position = item.position + velocity * dt
                item.velocity = velocity
                continue
            # めり込まない一番深い位置まで落とす
            low, high = 0.0, self.fall_speed * dt
            if not self._item_blocked(item, item.position - np.array([0.0, 0.0, high])):
                low = high
            else:
                for _ in range(30):
                    middle = (low + high) / 2.0
                    if self._item_blocked(item, item.position - np.array([0.0, 0.0, middle])):
                        high = middle
                    else:
                        low = middle
            item.position = item.position - np.array([0.0, 0.0, low])
            item.velocity = np.array([0.0, 0.0, -low / dt])

    def _item_blocked(self, item, p):
        if self.environment.penetrates(p / self.edge_length):
            return True
        limit = self.edge_length * (1.0 - 1e-6)
        others = [o.position for o in self._items() if o is not item]
        return any(np.all(np.abs(q - p) < limit) for q in [*self.positions().values(), *others])

    def object_positions(self):
        """物 (objects) の中心 [m] の並び."""
        return [o.position.copy() for o in self.objects]

    def payload_position(self):
        """物の中心 [m] (物が無ければ None)."""
        return None if self.payload is None else self.payload.position.copy()

    def _fall(self, positions, dt):
        """全体をまとめて、どれかが床・障害物に載るまで落とす."""
        drop = self.fall_speed * dt
        low, high = 0.0, drop
        if not self._penetrates({i: p - np.array([0.0, 0.0, high]) for i, p in positions.items()}):
            low = high
        else:
            for _ in range(30):  # めり込まない一番深い位置を二分法で探す
                middle = (low + high) / 2.0
                trial = {i: p - np.array([0.0, 0.0, middle]) for i, p in positions.items()}
                if self._penetrates(trial):
                    high = middle
                else:
                    low = middle
        velocity = np.array([0.0, 0.0, -low / dt])
        self._apply({i: p - np.array([0.0, 0.0, low]) for i, p in positions.items()},
                    {i: velocity.copy() for i in positions})

    def _apply(self, positions, velocities):
        for module_id, position in positions.items():
            self._physics.modules[module_id].position = position
        self._velocities = velocities

    @staticmethod
    def _next(scheduled, period, now):
        while scheduled <= now:
            scheduled += period
        return scheduled

    def _receive_beacons(self, senders, now):
        """送信した senders のビーコンを、向かい合っている負の側の受信器が受ける."""
        positions = self.positions()
        limit = self.ir_range * self.edge_length
        for contact in self._physics.find_contacts():
            if contact.upper not in senders:
                continue
            offset = positions[contact.upper] - positions[contact.lower]
            others = [k for k in range(3) if k != contact.axis]
            if (abs(offset[contact.axis] - self.edge_length) <= limit
                    and all(abs(offset[k]) <= limit for k in others)):
                face = FACES[POSITIVE_FACE[contact.axis]]
                if (contact.lower, face) in self.dead_faces:
                    continue
                # ビーコンの address は uint8
                self.modules[contact.lower].receivers[face] = [contact.upper & 0xFF, now]

    # ------------------------------------------------------------
    # 出力
    # ------------------------------------------------------------

    def positions(self):
        """{ID: 本当の位置 [m]}."""
        return {i: m.position.copy() for i, m in self._physics.modules.items()}

    def velocities(self):
        """{ID: 本当の速度 [m/s]} (最後に進めたときのもの)."""
        if not self._velocities:
            return self._physics.velocities()
        return {i: v.copy() for i, v in self._velocities.items()}

    def grid_positions(self):
        """{ID: 最も近い格子点}."""
        return {
            i: tuple(int(v) for v in np.rint(p / self.edge_length))
            for i, p in self.positions().items()}
