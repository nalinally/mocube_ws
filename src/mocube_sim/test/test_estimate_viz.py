from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, TransformStamped
from mocube_sim.estimate_viz import estimate_velocities, parking_positions, tf_orientations
from mocube_sim.markers import true_markers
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


def test_tf_orientations_picks_only_modules():
    def transform(parent, child):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.rotation = Quaternion(x=0.6, w=0.8)
        return t
    found = tf_orientations(
        [transform('world', 'mocube_4'), transform('map', 'mocube_5'),
         transform('world', 'mocube_4_imu'), transform('world', '7')], 'world', 'mocube_')
    assert found == {4: Quaternion(x=0.6, w=0.8)}


def test_only_cubes_with_an_orientation_tilt():
    markers = true_markers(
        {1: (0, 0, 0), 2: (1, 0, 0)}, {}, 1.0, 'world', Time(),
        orientations={2: Quaternion(x=0.6, w=0.8)})
    cubes = {m.id: m.pose.orientation for m in markers if m.ns == 'true'}
    assert cubes == {1: Quaternion(w=1.0), 2: Quaternion(x=0.6, w=0.8)}
