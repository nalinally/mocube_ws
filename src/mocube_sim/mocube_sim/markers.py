"""
RViz 用のマーカーを作る.

- 本当の位置: 塗りつぶした立方体と ID の文字。止まっているものは灰色、動いているものは橙、原点のモジュール (origin_id、既定は ID3) は濃い灰色
- 推定の位置 (/module_states): 立方体の枠線。本当の位置とのずれが目で見える
- 実機 (estimate_viz): 本当の位置が無いので、推定の位置を立方体で描く。オフラインのモジュールは赤、
  オンラインだが位置がまだ決まっていないモジュールは離れた待機列に半透明の黄で描く
"""

from itertools import product

from geometry_msgs.msg import Point
from mocube_estimator.estimator import DEFAULT_ORIGIN_ID
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

STILL = ColorRGBA(r=0.75, g=0.78, b=0.82, a=0.9)
FIXED = ColorRGBA(r=0.35, g=0.37, b=0.40, a=0.9)
MOVING = ColorRGBA(r=1.0, g=0.55, b=0.1, a=0.95)
TEXT = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
ESTIMATE = ColorRGBA(r=0.1, g=0.8, b=1.0, a=1.0)
OFFLINE = ColorRGBA(r=0.85, g=0.2, b=0.2, a=0.9)
UNPLACED = ColorRGBA(r=0.95, g=0.85, b=0.2, a=0.4)
OBSTACLE = ColorRGBA(r=0.55, g=0.42, b=0.3, a=0.85)
FLOOR = ColorRGBA(r=0.45, g=0.45, b=0.45, a=0.35)
PAYLOAD = ColorRGBA(r=0.2, g=0.45, b=0.95, a=0.95)
GOAL = ColorRGBA(r=0.2, g=0.85, b=0.3, a=0.35)

MOVING_SPEED = 1e-5  # これより速ければ動いているとみなす [m/s]


def _cube_edges(half):
    """中心が原点、一辺 2 * half の立方体の 12 本の辺 (端点の組)."""
    corners = list(product((-half, half), repeat=3))
    edges = []
    for i, a in enumerate(corners):
        for b in corners[i + 1:]:
            if sum(x != y for x, y in zip(a, b)) == 1:
                edges.append((a, b))
    return edges


def true_markers(positions, velocities, edge_length, frame_id, stamp, offline=(), ns='true',
                 unplaced=(), fixed_id=DEFAULT_ORIGIN_ID, orientations=None):
    """
    位置 {ID: [x, y, z]} から、立方体と ID の文字のマーカーを作る.

    シミュレータでは本当の位置、実機 (estimate_viz) では推定の位置を渡す。
    offline の ID は赤、unplaced の ID は半透明の黄、fixed_id (原点のモジュール) は濃い灰色で描く。
    orientations {ID: Quaternion} を渡すと、その ID の立方体を中心のまわりに傾ける (無い ID は傾けない)。
    ns は立方体のマーカーの名前空間 (RViz で表示を切り替える単位)。
    """
    markers = []
    size = edge_length * 0.96  # 隣どうしの境目が見えるよう少し小さく
    for module_id, position in sorted(positions.items()):
        center = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
        speed = float(sum(v * v for v in velocities.get(module_id, (0.0, 0.0, 0.0))) ** 0.5)
        if module_id in unplaced:
            color = UNPLACED
        elif module_id in offline:
            color = OFFLINE
        elif speed > MOVING_SPEED:
            color = MOVING
        elif module_id == fixed_id:
            color = FIXED
        else:
            color = STILL

        cube = Marker()
        cube.header.frame_id = frame_id
        cube.header.stamp = stamp
        cube.ns = ns
        cube.id = module_id
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.pose.position = center
        if orientations and module_id in orientations:
            cube.pose.orientation = orientations[module_id]
        else:
            cube.pose.orientation.w = 1.0
        cube.scale.x = cube.scale.y = cube.scale.z = size
        cube.color = color
        markers.append(cube)

        text = Marker()
        text.header.frame_id = frame_id
        text.header.stamp = stamp
        text.ns = 'id'
        text.id = module_id
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position = Point(x=center.x, y=center.y, z=center.z + edge_length * 0.55)
        text.pose.orientation.w = 1.0
        text.scale.z = edge_length * 0.35
        text.color = TEXT
        text.text = str(module_id)
        markers.append(text)
    return markers


def estimate_markers(positions, edge_length, frame_id, stamp):
    """推定の位置 {ID: [x, y, z]} から、立方体の枠線のマーカーを 1 つ作る."""
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = 'estimate'
    marker.id = 0
    marker.type = Marker.LINE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = edge_length * 0.02  # 線の太さ
    marker.color = ESTIMATE
    if not positions:
        marker.action = Marker.DELETE
        return [marker]
    edges = _cube_edges(edge_length * 0.5)
    for position in positions.values():
        for a, b in edges:
            for corner in (a, b):
                marker.points.append(Point(
                    x=float(position[0] + corner[0]),
                    y=float(position[1] + corner[1]),
                    z=float(position[2] + corner[2])))
    return [marker]


def environment_markers(environment, around, edge_length, frame_id):
    """
    床・溝・障害物 (mocube_planner の Environment) を、セルごとの立方体のマーカー 2 つ (床と障害物) にする.

    around はモジュールの格子座標の並び (床が無限のとき、その周りだけ描く)。stamp は呼ぶ側で入れる。
    """
    floor = Marker()
    floor.ns = 'floor'
    obstacle = Marker()
    obstacle.ns = 'obstacle'
    for marker, color in ((floor, FLOOR), (obstacle, OBSTACLE)):
        marker.header.frame_id = frame_id
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = edge_length
        marker.color = color
    for cell in sorted(environment.display_cells(around=around)):
        point = Point(x=cell[0] * edge_length, y=cell[1] * edge_length, z=cell[2] * edge_length)
        (floor if cell[2] < 0 else obstacle).points.append(point)
    return [m for m in (floor, obstacle) if m.points]


def payload_markers(position, goal, edge_length, frame_id, stamp):
    """物 (青い箱、一辺の 0.8 倍) と運ぶ先 (緑の半透明) のマーカー. position は中心 [m]、goal は格子座標."""
    markers = []
    for ns, center, color, scale in (
            ('payload', position, PAYLOAD, 0.8),
            ('payload_goal', None if goal is None else [v * edge_length for v in goal], GOAL, 0.9)):
        if center is None:
            continue
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = ns
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position = Point(x=float(center[0]), y=float(center[1]), z=float(center[2]))
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = edge_length * scale
        marker.color = color
        markers.append(marker)
    return markers
