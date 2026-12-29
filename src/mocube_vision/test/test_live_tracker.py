import cv2
from mocube_vision.face_tracker import pose_matrix, project
from mocube_vision.live_tracker import arrange, assign_ids, FACE_CELLS, FACE_FILE, LiveTracker
import numpy as np
import pytest

EDGE = 0.1131
TRUE = np.array([[150.0, 3.0, 300.0], [-2.0, -152.0, 640.0], [-0.004, 0.003, 1.0]])
CELLS = {3: (0, 0), 4: (1, 0), 1: (2, 0), 2: (2, 1), 5: (2, 2)}


def draw(places):
    """本物の面の見本 (face.png) を、斜めから見た並びに貼った画像を作る."""
    face = cv2.imread(FACE_FILE, cv2.IMREAD_GRAYSCALE)
    n = face.shape[0]
    image = np.full((800, 960), 90, np.uint8)
    to_cell = np.array([[FACE_CELLS / n, 0, -FACE_CELLS / 2], [0, -FACE_CELLS / n, FACE_CELLS / 2],
                        [0, 0, 1.0]])
    for u, v, angle in places:
        outline = project(TRUE @ pose_matrix(u, v, angle),
                          [(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)])
        cv2.fillConvexPoly(image, np.round(outline).astype(np.int32), 30)
        cv2.warpPerspective(face, TRUE @ pose_matrix(u, v, angle) @ to_cell, (960, 800), image,
                            cv2.INTER_AREA, cv2.BORDER_TRANSPARENT)
    return image


def states(cells, y=0.0):
    return {i: (u * EDGE, y, v * EDGE) for i, (u, v) in cells.items()}


def started(cells=CELLS):
    tracker = LiveTracker(EDGE, log=lambda _: None)
    tracker.set_states(states(cells))
    image = draw([(*c, 0.0) for c in cells.values()])
    for t in (0.0, 1.0, 1.1, 1.2):
        poses = tracker.process(t, image)
    return tracker, poses


def test_finds_modules_and_gives_ids():
    _, poses = started()
    assert set(poses) == set(CELLS)
    for i, (u, v) in CELLS.items():
        assert (poses[i].u, poses[i].v) == pytest.approx((u, v), abs=0.01)


def test_starts_with_the_origin_module_on_top():
    # 推定の座標では、ID1 (原点) より下の台が z < 0 にいる
    tracker = LiveTracker(EDGE, log=lambda _: None)
    cells = {i: (u - 2, v - 2) for i, (u, v) in CELLS.items()}
    tracker.set_states(states(cells))
    image = draw([(*c, 0.0) for c in CELLS.values()])
    for t in (0.0, 1.0, 1.1, 1.2):
        poses = tracker.process(t, image)
    assert set(poses) == set(cells)
    for i, cell in cells.items():
        assert (poses[i].u, poses[i].v) == pytest.approx(cell, abs=0.01)


def test_follows_a_moving_module_and_updates_its_home():
    tracker, poses = started()
    first = poses[5].u
    t = 2.0
    for u in [*np.arange(1.96, 0.999, -0.04), *[1.0] * 30]:
        tracker.set_states(states({**CELLS, 5: (u, 2)}))
        image = draw([(*c, 0.0) for i, c in CELLS.items() if i != 5] + [(u, 2, 0.0)])
        poses = tracker.process(t, image)
        t += 0.04
        assert poses[5].u - first == pytest.approx(u - 2, abs=0.015)
        assert poses[1].u == pytest.approx(2, abs=0.01)
    assert tracker.home[5] == (1, 2)


def test_origin_module_rising_is_measured_from_the_origin_module():
    # 床にいる原点の ID1 が上がる。推定の座標では、ほかの全員が下がる。途中で少し傾き、一度隠れる
    cells = {1: (2, 0), 5: (1, 0), 4: (1, 1), 3: (0, 0), 2: (0, 1)}
    tracker, _ = started(cells)
    t = 2.0
    for k, s in enumerate([*np.arange(0.0, 1.0001, 0.04), *[1.0] * 30]):
        tracker.set_states(states({i: (u, v - s * (i != 1)) for i, (u, v) in cells.items()}))
        hidden = 10 <= k < 13
        tilt = 1.0 if 0.0 < s < 1.0 else 0.0
        poses = tracker.process(t, draw(
            [(*c, 0.0) for i, c in cells.items() if i != 1] + [(2, s, tilt)] * (not hidden)))
        t += 0.04
        if hidden:
            continue
        assert (poses[1].u, poses[1].v) == pytest.approx((2, 0), abs=0.015)
        for i in (2, 3, 4, 5):
            assert (poses[i].u, poses[i].v) == pytest.approx(
                (cells[i][0], cells[i][1] - s), abs=0.02)
    assert tracker.home == {i: (u, v - (i != 1)) for i, (u, v) in cells.items()}


def test_does_not_start_if_the_estimate_has_a_different_shape():
    tracker = LiveTracker(EDGE, log=lambda _: None)
    tracker.set_states(states({**CELLS, 5: (1, 1)}))
    image = draw([(*c, 0.0) for c in CELLS.values()])
    assert [tracker.process(t, image) for t in (0.0, 1.0)] == [{}, {}]


def test_does_not_start_while_the_estimate_is_moving():
    tracker = LiveTracker(EDGE, log=lambda _: None)
    image = draw([(*c, 0.0) for c in CELLS.values()])
    for t in (0.0, 1.0, 2.0):
        tracker.set_states(states({**CELLS, 5: (2, 2 + 0.01 * t)}))
        assert tracker.process(t, image) == {}


def test_arrange_and_ids():
    faces = [(100, 300, 100, 1), (201, 302, 100, 1), (199, 201, 100, 1), (600, 100, 100, 1)]
    cells = arrange(faces)
    assert len(cells) == 3
    known = {7: (4, 1), 8: (5, 1), 9: (5, 2)}
    u, v = assign_ids(cells, known)
    assert {(a + u, b + v): i for (a, b), i in cells.items()} == {(4, 1): 0, (5, 1): 1, (5, 2): 2}
    assert assign_ids(cells, {7: (4, 1), 8: (5, 1), 9: (4, 2)}) is None
