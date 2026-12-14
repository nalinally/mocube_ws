from mocube_sim.estimate_viz import estimate_velocities, parking_positions
import pytest


def test_estimate_velocities():
    previous = {0: (0.0, 0.0, 0.0), 1: (1.0, 0.0, 0.0)}
    positions = {0: (0.0, 0.0, 0.0), 1: (1.0, 0.2, 0.0), 2: (5.0, 5.0, 5.0)}
    velocities = estimate_velocities(previous, positions, 0.5)
    assert velocities[0] == (0.0, 0.0, 0.0)
    assert velocities[1] == pytest.approx((0.0, 0.4, 0.0))
    assert velocities[2] == (0.0, 0.0, 0.0)  # 前回に無い ID


def test_estimate_velocities_without_dt():
    assert estimate_velocities({1: (0.0, 0.0, 0.0)}, {1: (1.0, 0.0, 0.0)}, 0.0) == {
        1: (0.0, 0.0, 0.0)}


def test_parking_positions_below_structure():
    positions = {0: (0.0, 0.0, 0.0), 3: (0.1, -0.1, 0.1)}
    parked = parking_positions({2, 1}, positions, 0.1)
    assert parked[1] == pytest.approx((0.0, -0.3, 0.0))
    assert parked[2] == pytest.approx((0.15, -0.3, 0.0))


def test_parking_positions_empty():
    assert parking_positions(set(), {0: (0.0, 0.0, 0.0)}, 0.1) == {}
    assert parking_positions({1}, {}, 0.1)[1] == pytest.approx((0.0, -0.2, 0.0))
