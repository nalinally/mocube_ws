"""
画像の中のモジュールを自動で見つけ、ID を決めて、位置と傾きを追い続ける. ROS に依存しない.

  1. 面の見本 (face.png) に似た所を探し、隣どうしの並びから格子に載せる (detect_faces, arrange)
  2. 推定位置 (/module_states) の並びと同じ形になる平行移動を探し、ID を決める (assign_ids)
  3. それぞれの面の見本を撮り直し、毎コマ追う (LiveTracker)

カメラは b 面と同じ側 (l 面の側) から見ていて、画像の右が +x、上が +z とみなす。奥行き (y) は測れない。
いちばん手前の列 (y がいちばん小さい) だけを追う。
"""

import os

import cv2
from mocube_estimator.ground import stays
from mocube_vision.face_tracker import (
    calibrate,
    common_motion,
    FaceTracker,
    move_pose,
    Pose,
    pose_matrix,
    project,
)
import numpy as np

FACE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'face.png')
FACE_CELLS = 144 / 160  # face.png の一辺 [マス]
MIN_DETECTION = 0.6
LEARN_FRAMES = 8
MOVED_CELLS = 0.02      # 格子点からこれより離れたら、枠の色を変える
ON_GRID_CELLS = 0.1     # 止まっている推定が、格子点に載っているとみなす範囲 (行き過ぎて止まった分を許す)
STILL_CELLS = 0.005     # 推定がこれだけ変わったら、動いたとみなす (画像で直した推定は少しゆらぐ)
STILL_S = 0.5           # 推定がこの時間変わらなければ、止まっているとみなす


def detect_faces(gray, width=960):
    """面を探し、[(中心の画素 x, y, 1 マスの画素数, 一致度)] を返す."""
    face = cv2.imread(FACE_FILE, cv2.IMREAD_GRAYSCALE)
    scale = min(1.0, width / gray.shape[1])
    image = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    found = []
    for size in np.arange(48, 118, 3):  # 縮めた画像での 1 マスの画素数
        for aspect in (0.94, 1.0, 1.06):
            shape = (int(size * FACE_CELLS * aspect), int(size * FACE_CELLS))
            sample = cv2.resize(face, shape, interpolation=cv2.INTER_AREA)
            result = cv2.matchTemplate(image, sample, cv2.TM_CCOEFF_NORMED)
            while True:
                _, score, _, (x, y) = cv2.minMaxLoc(result)
                if score < MIN_DETECTION:
                    break
                found.append((score, (x + shape[0] / 2) / scale, (y + shape[1] / 2) / scale,
                              size / scale))
                cv2.circle(result, (x, y), int(size * 0.4), -1, -1)
    kept = []
    for score, x, y, size in sorted(found, reverse=True):
        if all(np.hypot(x - a, y - b) > 0.5 * s for a, b, s, _ in kept):
            kept.append((x, y, size, score))
    return kept


def arrange(faces):
    """隣り合う面をたどって格子に並べ、いちばん大きい塊を {(列, 段): 面の番号} で返す."""
    best, left = {}, set(range(len(faces)))
    while left:
        start = left.pop()
        cells, stack = {(0, 0): start}, [((0, 0), start)]
        while stack:
            (u, v), i = stack.pop()
            x, y, size, _ = faces[i]
            for j in list(left):
                a, b = (faces[j][0] - x) / size, (y - faces[j][1]) / size
                du, dv = round(a), round(b)
                if (abs(du) + abs(dv) == 1 and max(abs(a - du), abs(b - dv)) < 0.2
                        and (u + du, v + dv) not in cells):
                    left.discard(j)
                    cells[(u + du, v + dv)] = j
                    stack.append(((u + du, v + dv), j))
        if len(cells) > len(best):
            best = cells
    return best


def assign_ids(cells, known):
    """
    画像の並び (格子点の集まり) を、推定の並び {ID: (x, z)} に重ねる平行移動を返す.

    形がちょうど同じときだけ返し、違えば None。同じ形に重なる平行移動は 1 通りしかない。
    """
    if not cells or len(cells) != len(known):
        return None
    shift = np.min(list(known.values()), axis=0) - np.min(list(cells), axis=0)
    moved = {(u + shift[0], v + shift[1]) for u, v in cells}
    return tuple(int(s) for s in shift) if moved == set(known.values()) else None


def rough_homography(faces, cells):
    """面の中心と大きさから、格子 -> 画像 の射影変換の見当をつける."""
    grid, pixels = [], []
    for (u, v), i in cells.items():
        x, y, size, _ = faces[i]
        for a in (-0.5, 0.5):
            for b in (-0.5, 0.5):
                grid.append((u + a, v + b))
                pixels.append((x + a * size, y - b * size))
    return cv2.findHomography(np.array(grid, float), np.array(pixels, float))[0]


class LiveTracker:
    """画像と推定位置を受けて、モジュールの位置を測る."""

    def __init__(self, edge_length=0.1131, log=print):
        self.homography = None
        self.poses = {}        # ID -> 直した Pose (見えなければ None)
        self.home = {}         # ID -> 最後に止まっていた格子点 (列, 段)
        self._edge = edge_length
        self._log = log
        self._states = {}      # ID -> 推定位置 [マス]
        self._seen_states = {}  # ID -> 最後に動いたとみなしたときの推定位置
        self._changed = {}      # ID -> 推定が最後に変わった時刻
        self._trackers = {}
        self._to_grid = np.eye(3)  # 画像の格子から推定の座標への変換 [マス]
        self._learned = 0
        self._last_problem = None
        self._retry_at = 0.0

    def set_states(self, positions):
        """推定位置 {ID: (x, y, z) [m]} を渡す."""
        self._states = {i: np.array(p) / self._edge for i, p in positions.items()}

    def _note_changes(self, t):
        for i, place in self._states.items():
            last = self._seen_states.get(i)
            if last is None or np.abs(place - last).max() > STILL_CELLS:
                self._changed[i] = t
                self._seen_states[i] = place

    def _still(self, i, t):
        return t - self._changed.get(i, t) >= STILL_S

    def _front(self, t):
        """いちばん手前の列の {ID: (x, z)} [マス]. 動いているか格子点から外れた台があれば None."""
        states = self._states
        if not states or not all(self._still(i, t) and np.abs(p - np.rint(p)).max() < ON_GRID_CELLS
                                 for i, p in states.items()):
            return None
        front = min(round(p[1]) for p in states.values())
        return {i: (round(p[0]), round(p[2])) for i, p in states.items() if round(p[1]) == front}

    def _problem(self, text):
        if text != self._last_problem:
            self._last_problem = text
            self._log(text)

    def _start(self, t, gray):
        """面を探して測り始める. 推定が決まっていなくて探さなかったら False."""
        known = self._front(t)
        if known is None:
            self._problem('画像の測定: 全モジュールの位置が決まるのを待っています')
            return False
        faces, cells, shift = [], {}, None
        for width in (960, 1920, 480):  # 小さく、または大きく写っているときも探す
            faces = detect_faces(gray, width)
            cells = arrange(faces)
            shift = assign_ids(cells, known)
            if shift:
                break
        if shift is None:
            self._problem(f'画像の測定: 見つけた {len(cells)} 台の並び {sorted(cells)} が、推定の並び '
                          f'{sorted(known.values())} と合いません。探し直します')
            return True
        cells = {(u + shift[0], v + shift[1]): i for (u, v), i in cells.items()}
        try:
            rough = rough_homography(faces, cells)
            homography, rms = calibrate(gray, list(cells), homography=rough)
        except (ValueError, cv2.error, np.linalg.LinAlgError) as e:
            self._problem(f'画像の測定: 格子を合わせられません ({e})。探し直します')
            return True
        if rms > 0.03:
            self._problem(f'画像の測定: 格子とのずれが大きすぎます ({rms * 113.1:.1f} mm)。探し直します')
            return True
        self.homography = homography
        self.home = dict(known)
        self._trackers = {i: FaceTracker(homography, cell) for i, cell in known.items()}
        self._learned = 0
        self._last_problem = None
        self._log(f'画像の測定を始めました: ID {sorted(known)}、格子とのずれ {rms * 113.1:.1f} mm')
        return True

    def process(self, t, gray):
        """時刻 t のコマを測り、{ID: Pose} (測れたものだけ) を返す. まだ始められなければ空."""
        self._note_changes(t)
        if self.homography is None:
            if t >= self._retry_at:
                # 探すのは重いので、見つからなければ 1 秒おく
                self._retry_at = t + (1.0 if self._start(t, gray) else 0.1)
            if self.homography is None:
                return {}
        moving = self._update_home(t)
        if self._learned < LEARN_FRAMES and not moving:
            for tracker in self._trackers.values():
                tracker.learn(gray)
            self._learned += 1
        poses = {i: self._follow(i, tracker, gray) for i, tracker in self._trackers.items()}
        self.poses = self._place(poses, moving)
        return {i: p for i, p in self.poses.items() if p is not None}

    def _place(self, poses, moving):
        """
        画像の格子での Pose を、推定の座標での Pose に直す.

        床に対して止まっている台を目印にして、カメラの揺れを消す。原点のモジュールが動く手では、推定の座標が
        変わるほうの台が目印になるので、座標の変わらない台が元の格子点に来るように、全体を平行移動する
        (1 台だけの傾きで全体を回すと、離れた台がずれるため、回さない)。
        """
        lost = {i: None for i in poses}
        shifting = set()
        if moving:
            step = max((self._states[i][[0, 2]] - self.home[i] for i in moving),
                       key=lambda d: np.abs(d).max())
            side = stays({i: (u, 0, v) for i, (u, v) in self.home.items()},
                         moving, (step[0], 0.0, step[1]))
            if side & set(moving):
                shifting = set(self.home) - side
        matrix = common_motion(poses, self.home, shifting or moving)
        if matrix is None:
            return lost
        if shifting:
            slides = [np.subtract((p.u, p.v), self.home[i]) for i, p in (
                (i, move_pose(matrix, poses[i])) for i in shifting if poses.get(i))]
            if not slides:
                return lost
            back = np.eye(3)
            back[:2, 2] = -np.mean(slides, axis=0)
            matrix = back @ matrix
        self._to_grid = matrix
        return {i: p and move_pose(matrix, p) for i, p in poses.items()}

    def _follow(self, i, tracker, gray):
        if tracker.template is None:
            tracker.learn(gray)
        pose = tracker.update(gray)
        if pose is None and i in self._states:
            # 見失ったら、推定位置のまわりも探す
            last = tracker.pose
            x, _, z = self._states[i]
            u, v = project(np.linalg.inv(self._to_grid), [(x, z)])[0]
            tracker.pose = Pose(float(u), float(v), 0.0, 0.0)
            pose = tracker.update(gray)
            if pose is None:
                tracker.pose = last
        return pose

    def _update_home(self, t):
        """止まった格子点を覚え直し、動いているモジュールの ID を返す."""
        moving = []
        for i, home in self.home.items():
            state = self._states.get(i)
            if state is None:
                continue
            grid = (round(state[0]), round(state[2]))
            if not self._still(i, t):
                moving.append(i)
            elif grid != home:
                pose = self.poses.get(i)
                # 推定だけが着いたことになっているときは、まだ途中とみなす
                if pose and max(abs(pose.u - grid[0]), abs(pose.v - grid[1])) < ON_GRID_CELLS:
                    self.home[i] = grid
                else:
                    moving.append(i)
        return moving

    def positions(self, poses):
        """測った位置を {ID: (x, y, z) [m]} にする. y は測れないので nan."""
        return {i: (p.u * self._edge, float('nan'), p.v * self._edge) for i, p in poses.items()}

    def draw(self, image, scale):
        """元の画像を scale 倍に縮めた image に、面の枠と、格子点からの進み・傾きを書く."""
        if self.homography is None:
            return
        zoom = np.diag([scale, scale, 1.0]) @ self.homography
        size = image.shape[1] / 1280
        for i, pose in list(self.poses.items()):
            if pose is None:
                continue
            matrix = zoom @ pose_matrix(pose.u, pose.v, pose.angle)
            corners = project(matrix, [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)])
            shift = np.array([pose.u, pose.v]) - self.home[i]
            moved = shift[np.argmax(np.abs(shift))]
            color = (0, 200, 255) if abs(moved) > MOVED_CELLS else (0, 220, 0)
            cv2.polylines(image, [np.round(corners).astype(np.int32)], True, color,
                          max(1, round(2 * size)), cv2.LINE_AA)
            lines = ((0.27, f'ID{i} {moved:+.2f}'), (-0.33, f'{pose.angle:+.1f} deg'))
            for height, text in lines:
                x, y = project(matrix, [(-.42, height)])[0]
                for ink, thick in (((0, 0, 0), 4), (color, 1)):
                    cv2.putText(image, text, (int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                                0.45 * size, ink, max(1, round(thick * size)), cv2.LINE_AA)
