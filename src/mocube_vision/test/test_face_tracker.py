import cv2
from mocube_vision.face_tracker import (
    calibrate,
    FaceTracker,
    homography_from_windows,
    Pose,
    pose_matrix,
    project,
    remove_common_motion,
    WINDOW_U,
)
import numpy as np
import pytest

TRUE = np.array([[118.0, 4.0, 190.0], [-3.0, -121.0, 420.0], [-0.004, 0.003, 1.0]])


def draw(poses):
    """モジュールの面に似せた絵を、斜めから見た画像にする. 4 倍で描いて縮め、縁をなめらかにする."""
    scale = 4
    image = np.full((560 * scale, 520 * scale), 60, np.uint8)
    zoom = np.diag([scale, scale, 1.0])
    shapes = [((-0.5, -0.5, 0.5, 0.5), 25)]
    shapes += [((a, b, a + 0.34, b + 0.27), 190) for a in (-0.45, 0.11) for b in (-0.44, 0.17)]
    shapes += [((a, -0.10, a + 0.34, 0.10), 180) for a in (-0.45, 0.11)]
    shapes += [((a - 0.03, -0.08, a + 0.03, 0.08), 15) for a in (WINDOW_U, 0.19)]
    for pose in poses:
        for (a, b, c, d), color in shapes:
            corners = project(zoom @ TRUE @ pose_matrix(*pose), [(a, b), (c, b), (c, d), (a, d)])
            cv2.fillConvexPoly(image, np.round(corners * 16).astype(np.int32), color,
                               cv2.LINE_AA, 4)
    image = cv2.resize(image, None, fx=1 / scale, fy=1 / scale, interpolation=cv2.INTER_AREA)
    noise = np.random.default_rng(0).normal(0, 2, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


CELLS = [(0, 0), (1, 0), (0, 1), (-1, 0), (-1, 1)]


def rough_windows():
    """手で読んだ目印の代わり (数画素ずらす)."""
    shift = np.random.default_rng(1).uniform(-2.5, 2.5, (len(CELLS), 2))
    return {c: tuple(project(TRUE, (c[0] + WINDOW_U, c[1]))[0] + s)
            for c, s in zip(CELLS, shift)}


def test_calibrate_recovers_the_grid_from_rough_points():
    image = draw([(*c, 0.0) for c in CELLS])
    points = [(u + a, v + b) for u, v in CELLS for a in (-.4, .4) for b in (-.4, .4)]
    homography, rms = calibrate(image, rough_windows())
    error = project(np.linalg.inv(homography) @ TRUE, points) - points
    error -= error.mean(0)  # 全体の平行移動は、進みには効かない
    rough = homography_from_windows(rough_windows())
    before = project(np.linalg.inv(rough) @ TRUE, points) - points
    assert rms < 0.01
    assert np.abs(error).max() < 0.01 < np.abs(before).max()


def test_tracks_a_full_module_of_motion():
    still = [(*c, 0.0) for c in CELLS if c != (1, 0)]
    first = draw([*still, (1, 0, 0.0)])
    homography, _ = calibrate(first, rough_windows())
    tracker = FaceTracker(homography, (1, 0))
    tracker.learn(first)
    start = tracker.update(first)
    for v in np.arange(0.04, 1.001, 0.04):
        angle = 2.0 * np.sin(v * 6)
        pose = tracker.update(draw([*still, (1, v, angle)]))
        assert pose.v - start.v == pytest.approx(v, abs=0.01)
        assert pose.angle - start.angle == pytest.approx(angle, abs=0.3)


def test_hidden_face_gives_no_measurement():
    first = draw([(*c, 0.0) for c in CELLS])
    tracker = FaceTracker(TRUE, (1, 0))
    tracker.learn(first)
    assert tracker.update(first) is not None
    assert tracker.update(np.full_like(first, 128)) is None
    assert tracker.update(first) is not None


def test_common_motion_is_removed_even_if_upper_modules_are_pushed():
    cells = {1: (0, 0), 2: (0, 1), 3: (1, 0), 4: (-1, 0), 5: (-1, 1)}
    shake = pose_matrix(0.02, -0.01, 0.5)
    real = {1: (0, 0, 0), 2: (-0.05, 1.08, 3.5), 3: (1, 0.5, 1.0), 4: (-1, 0, 0),
            5: (-1.05, 1.02, 3.5)}
    seen = {}
    for i, p in real.items():
        m = shake @ pose_matrix(*p)
        seen[i] = Pose(m[0, 2], m[1, 2], np.degrees(np.arctan2(m[1, 0], m[0, 0])), 1.0)
    fixed = remove_common_motion(seen, cells, [3])
    for i, (u, v, angle) in real.items():
        assert (fixed[i].u, fixed[i].v, fixed[i].angle) == pytest.approx((u, v, angle), abs=1e-6)
