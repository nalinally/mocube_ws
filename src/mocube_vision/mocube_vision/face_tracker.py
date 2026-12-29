"""
画像から、モジュールの面の位置 (マス単位) と傾きを測る. ROS に依存しない.

座標: 見えている面の中心を格子の座標で表す。u は画像の右、v は画像の上 (単位はマス)。
どのモジュールの面も同じ形なので、並びの分かっている最初のコマで、面の目印がちょうど 1 マス間隔に
並ぶように射影変換 (画像 <-> 格子) を合わせる (calibrate)。
追うときは、最初のコマの面の見本と毎回比べる (前のコマとの差を足さないので、誤差がたまらない)。
"""

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares

PX = 160            # 正面に直した図の 1 マスの画素数
HALF = (0.42, 0.44)  # 見本の半分の大きさ [マス] (左右、上下)。面の縁の段差と、隣の面が入らない大きさ
WINDOW_U = -0.187   # 左の小窓の中心の、面の中心からの位置 [マス]
MIN_SCORE = 0.80    # 一致度がこれより低いコマは測定なしとする


@dataclass
class Pose:
    """面の中心の位置 [マス] と傾き [deg] (反時計回りが正) と、見本との一致度."""

    u: float
    v: float
    angle: float
    score: float


def pose_matrix(u, v, angle):
    """面の座標 [マス] -> 格子の座標 [マス] の 3x3."""
    c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
    return np.array([[c, -s, u], [s, c, v], [0, 0, 1.0]])


def patch_matrix(half=HALF):
    """見本の画素 -> 面の座標 [マス] の 3x3 (画素は下向き、v は上向き)."""
    return np.array([[1 / PX, 0, -half[0]], [0, -1 / PX, half[1]], [0, 0, 1.0]])


def patch_size(half=HALF):
    return int(round(2 * half[0] * PX)) + 1, int(round(2 * half[1] * PX)) + 1


def project(matrix, points):
    points = np.asarray(points, float).reshape(-1, 2)
    return cv2.perspectiveTransform(points[None], np.asarray(matrix, float))[0]


def homography_from_windows(windows):
    """{格子 (u, v): 左の小窓の中心の画素 (x, y)} -> 格子 -> 画像 の射影変換 (初めの見当)."""
    cells = np.array([(u + WINDOW_U, v) for u, v in windows], float)
    return cv2.findHomography(cells, np.array(list(windows.values()), float))[0]


def cut(gray, homography, pose, half=HALF):
    """位置 pose にあるはずの面を、正面に直して切り出す."""
    matrix = homography @ pose_matrix(*pose) @ patch_matrix(half)
    return cv2.warpPerspective(
        gray, matrix, patch_size(half), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)


def _subpixel(result):
    _, score, _, (x, y) = cv2.minMaxLoc(result)

    def shift(a, b, c):
        d = a - 2 * b + c
        return 0.0 if d == 0 else (a - c) / (2 * d)
    if 0 < x < result.shape[1] - 1 and 0 < y < result.shape[0] - 1:
        return (x + shift(*result[y, x - 1:x + 2]), y + shift(*result[y - 1:y + 2, x]), score)
    return x, y, 0.0


def calibrate(gray, windows, rounds=4, homography=None):
    """
    射影変換 (格子 -> 画像) を合わせ、(変換, 残ったずれの RMS [マス]) を返す.

    面を 3x3 に分けた部分どうしを 1 台目と比べて対応点を作り、「同じ目印はちょうど格子の間隔だけ離れる」
    ように変換と目印の位置を同時に解く。初めの見当 (homography) を渡すときは、windows は格子点の列でよい。
    対応点が足りなければ ValueError。
    """
    cells = list(windows)
    if homography is None:
        homography = homography_from_windows(windows)
    marks = [(a, b) for a in (-0.27, 0.0, 0.27) for b in (-0.28, 0.0, 0.28)]
    half, margin = (0.14, 0.14), 0.07
    wide = (half[0] + margin, half[1] + margin)
    rms = np.inf
    for _ in range(rounds):
        cell_id, mark_id, pixels = [], [], []
        first = cells[0]
        for j, (a, b) in enumerate(marks):
            sample = cut(gray, homography, (first[0] + a, first[1] + b, 0.0), half)
            for i, (u, v) in enumerate(cells):
                area = cut(gray, homography, (u + a, v + b, 0.0), wide)
                x, y, score = _subpixel(cv2.matchTemplate(area, sample, cv2.TM_CCOEFF_NORMED))
                if score < 0.7:
                    continue
                spot = (u + a + x / PX - margin, v + b - (y / PX - margin))
                cell_id.append(i)
                mark_id.append(j)
                pixels.append(project(homography, spot)[0])
        if len(pixels) < 0.6 * len(marks) * len(cells):
            raise ValueError(f'面の目印が足りません ({len(pixels)} 個)')
        pixels = np.array(pixels)
        base = np.array(cells, float)[cell_id]

        def residual(p, pixels=pixels, base=base, mark_id=mark_id):
            inverse = np.append(p[:8], 1.0).reshape(3, 3)
            offsets = p[8:].reshape(-1, 2)
            error = project(inverse, pixels) - base - offsets[mark_id]
            # 目印の重心は動かさない (全体の平行移動が決まらないため)
            anchor = offsets.mean(0) - np.mean(marks, axis=0)
            return np.concatenate([error.ravel(), anchor * 10])
        inverse = np.linalg.inv(homography)
        start = np.concatenate([(inverse / inverse[2, 2]).ravel()[:8], np.ravel(marks)])
        scale = np.concatenate([np.maximum(np.abs(start[:8]), 1e-6), np.full(2 * len(marks), 0.1)])
        found = least_squares(residual, start, x_scale=scale, loss='soft_l1', f_scale=0.01)
        homography = np.linalg.inv(np.append(found.x[:8], 1.0).reshape(3, 3))
        rms = float(np.sqrt(np.mean(residual(found.x)[:-2] ** 2) * 2))
    return homography / homography[2, 2], rms


class FaceTracker:
    """1 台の面を追う."""

    def __init__(self, homography, cell):
        self.homography = homography
        self.pose = Pose(float(cell[0]), float(cell[1]), 0.0, 1.0)
        self._start = (float(cell[0]), float(cell[1]), 0.0)
        self._samples = []
        self.template = None

    def learn(self, gray):
        """止まっている間のコマを見本に足す (平均して雑音を減らす)."""
        self._samples.append(cut(gray, self.homography, self._start).astype(np.float32))
        self.template = np.mean(self._samples, axis=0)

    def update(self, gray):
        """このコマでの Pose. 見失ったら None (次のコマは最後に見えた所から探す)."""
        margin = 0.06
        wide = (HALF[0] + margin, HALF[1] + margin)
        u, v, angle = self.pose.u, self.pose.v, self.pose.angle
        # 前の位置のまわりを平行移動だけで探してから、傾きも入れて細かく合わせる
        area = cut(gray, self.homography, (u, v, angle), wide)
        x, y, _ = _subpixel(cv2.matchTemplate(
            area, self.template.astype(np.uint8), cv2.TM_CCOEFF_NORMED))
        warp = np.array([[1, 0, x], [0, 1, y]], np.float32)
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 1e-5)
        try:
            score, warp = cv2.findTransformECC(
                self.template, area.astype(np.float32), warp, cv2.MOTION_EUCLIDEAN,
                criteria, None, 5)
        except cv2.error:
            return None
        if score < MIN_SCORE:
            return None
        full = pose_matrix(u, v, angle) @ patch_matrix(wide) @ np.vstack([warp, [0, 0, 1]])
        middle = np.array([HALF[0] * PX, HALF[1] * PX, 1.0])
        center = full @ middle
        turn = np.degrees(np.arctan2(full[1, 0], full[0, 0]))
        self.pose = Pose(float(center[0]), float(center[1]), float(turn), float(score))
        return self.pose


def _corners(matrix):
    points = np.array([(a, b) for a in (-0.5, 0.5) for b in (-0.5, 0.5)])
    return points @ matrix[:2, :2].T + matrix[:2, 2]


def _rigid(source, target):
    """Source を target に重ねる回転と平行移動 (3x3)."""
    a, b = source.mean(0), target.mean(0)
    x, y = source - a, target - b
    angle = np.degrees(np.arctan2(np.sum(x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0]), np.sum(x * y)))
    matrix = pose_matrix(0.0, 0.0, angle)
    matrix[:2, 2] = b - matrix[:2, :2] @ a
    return matrix


def remove_common_motion(poses, cells, moving, tolerance=0.01):
    """
    床に載っていて動かないモジュールが元の格子点に来るように全体を動かし、カメラの揺れや全体の傾きを消す.

    poses は {ID: Pose か None}、cells は最初の格子点、moving は動くモジュールの ID。
    上のモジュールは、動かないはずでも押されて動くことがあるので、基準にするのは最初にいちばん下の段にいて
    動かないものだけ (1 台も無ければ、動かないもの全部)。その中で、いちばん多くの台の説明がつく動きを選ぶ
    (tolerance [マス] より外れたものは使わない)。基準が 1 台も見えなければ全部 None。
    """
    matrix = common_motion(poses, cells, moving, tolerance)
    return {i: None if matrix is None or p is None else move_pose(matrix, p)
            for i, p in poses.items()}


def move_pose(matrix, pose):
    """Pose を matrix (3x3) で動かす."""
    m = matrix @ pose_matrix(pose.u, pose.v, pose.angle)
    turn = np.degrees(np.arctan2(m[1, 0], m[0, 0]))
    return Pose(float(m[0, 2]), float(m[1, 2]), float(turn), pose.score)


def common_motion(poses, cells, moving, tolerance=0.01):
    """remove_common_motion で全体を動かす行列 (3x3). 基準が 1 台も見えなければ None."""
    still = [i for i in cells if i not in moving]
    floor = min(v for _, v in cells.values())
    still = [i for i in still if cells[i][1] == floor] or still
    still = [i for i in still if poses.get(i) is not None]
    if not still:
        return None
    seen = {i: _corners(pose_matrix(poses[i].u, poses[i].v, poses[i].angle)) for i in still}
    home = {i: _corners(pose_matrix(*cells[i], 0.0)) for i in still}

    def error(matrix, i):
        moved = seen[i] @ matrix[:2, :2].T + matrix[:2, 2]
        return float(np.linalg.norm(moved - home[i], axis=1).max())
    best = None
    for i in still:
        matrix = _rigid(seen[i], home[i])
        errors = {j: error(matrix, j) for j in still}
        good = [j for j in still if errors[j] <= tolerance]
        key = (-len(good), sum(errors[j] for j in good))
        if best is None or key < best[0]:
            best = (key, good)
    good = best[1]
    return _rigid(np.vstack([seen[j] for j in good]), np.vstack([home[j] for j in good]))
