import json

from mocube_sim.world import load_layout, NO_NEIGHBOR, relabel_origin, World
import numpy as np
import pytest

EDGE = 0.1131
GAIN = 0.001  # 1 deg あたり 1 mm/s


def run(world, until, dt=0.01):
    t = world.time
    while t < until - 1e-9:
        t = min(t + dt, until)
        world.advance(t)


def make_world(layout=None, **kwargs):
    kwargs.setdefault('origin_id', 1)  # 既定 (ID3) ではなく ID1 を固定にした並びで試す
    return World(layout or {1: (0, 0, 0), 2: (0, 1, 0)}, EDGE, GAIN, 0.0, **kwargs)


def test_servo_moves_neighbor_with_own_speed_gain():
    world = make_world()
    # 1 の r 面 (サーボ 1) の正回転で、+y 側の 2 が +x に動く
    world.send(1, b'KRS,setPos,1,-10')
    run(world, 2.0)
    position = world.positions()[2]
    assert position[0] == pytest.approx(0.02, abs=1e-6)
    assert position[1] == pytest.approx(EDGE)
    assert np.allclose(world.positions()[1], 0.0)


def test_origin_id_stays_fixed_even_with_smaller_id():
    # ID0 がいても、床に対して動かないのは origin_id (state_estimator と同じ)
    world = make_world({0: (0, -1, 0), 1: (0, 0, 0)})
    world.send(1, b'KRS,setPos,4,10')  # 1 の l 面の正回転で、-y 側の 0 が -z に動く
    run(world, 2.0)
    assert np.allclose(world.positions()[1], 0.0)
    assert world.positions()[0][2] == pytest.approx(-0.02, abs=1e-6)


def test_default_origin_is_id3():
    world = World({1: (0, 0, 0), 2: (0, 1, 0), 3: (1, 0, 0)}, EDGE, GAIN, 0.0)
    assert world.fixed_id == 3


def test_relabel_origin_swaps_plan_id1():
    layout = {1: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0)}
    assert relabel_origin(layout, 3) == {3: (0, 0, 0), 2: (-1, 0, 0), 1: (1, 0, 0)}
    assert relabel_origin(layout, 1) == layout
    assert relabel_origin(layout, 7) == {7: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0)}


def test_smallest_id_stays_fixed_without_origin_id():
    world = make_world({2: (0, 0, 0), 3: (0, 1, 0)})
    world.send(2, b'KRS,setPos,1,-10')
    run(world, 2.0)
    assert np.allclose(world.positions()[2], 0.0)
    assert world.positions()[3][0] == pytest.approx(0.02, abs=1e-6)


def test_free_and_stop_do_not_move():
    world = make_world()
    world.send(1, b'KRS,setPos,1,0')
    world.send(2, b'KRS,setFree,4')
    run(world, 1.0)
    assert np.allclose(world.positions()[2], (0, EDGE, 0))


def test_watchdog_stops_motion():
    world = make_world(snap_range=0.0)
    world.send(1, b'KRS,setPosWd,1,-10')
    run(world, 3.0)
    assert world.positions()[2][0] == pytest.approx(0.01, abs=2e-4)


def slide_world():
    # 2 が 1 の横を +x に滑り、3 の横へ移る (1 と 3 の r 面 (サーボ 1) を同じ向きに回す)
    return make_world({1: (0, 0, 0), 2: (0, 1, 0), 3: (1, 0, 0)})


def drive(world, angle):
    for module_id in (1, 3):
        world.send(module_id, f'KRS,setPos,1,{angle}'.encode())


def test_stopped_module_snaps_to_nearby_grid():
    world = slide_world()
    drive(world, -100)  # 0.1 m/s
    run(world, 1.03)  # 0.103 m: 1 マス (0.1131 m) の手前 10 mm
    assert world.positions()[2][0] == pytest.approx(0.103, abs=1e-6)  # 動いている間は寄せない
    drive(world, 0)
    run(world, 1.05)
    assert np.allclose(world.positions()[2], (EDGE, EDGE, 0))


def test_stopped_module_far_from_grid_stays():
    world = slide_world()
    drive(world, -100)
    run(world, 0.5)  # 0.05 m: 格子点から遠い
    drive(world, 0)
    run(world, 0.6)
    assert world.positions()[2][0] == pytest.approx(0.05, abs=1e-6)


def test_ir_received_only_by_negative_side_when_aligned():
    world = make_world()
    run(world, 0.2)
    address, t = world.modules[1].receivers['r']
    assert address == 2 and t > 0.0
    assert all(a == NO_NEIGHBOR for a, _ in world.modules[2].receivers.values())
    assert world.modules[1].receivers['u'][0] == NO_NEIGHBOR


def test_ir_stops_when_offset_exceeds_range():
    world = make_world(ir_range=0.1)
    world.send(1, b'KRS,setPos,1,-100')  # 0.1 m/s
    run(world, 0.5)
    _, last = world.modules[1].receivers['r']
    # ずれが 0.1 * 一辺 (約 11 mm, 約 0.11 s) を超えたら受けない。値は残る
    assert 0.0 < last <= 0.12
    assert world.modules[1].receivers['r'][0] == 2


def test_ir_received_again_at_next_cell():
    layout = {1: (0, 0, 0), 2: (1, 0, 0), 3: (0, 1, 0)}
    world = make_world(layout)
    # 1 の r サーボで 3 を +x へ 1 マス (113.1 mm を 100 mm/s)。
    # 途中から接する 2 の r サーボも同じ向きに回す (計画と同じ)
    world.send(1, b'KRS,setPos,1,-100')
    world.send(2, b'KRS,setPos,1,-100')
    run(world, EDGE / 0.1)
    world.send(1, b'KRS,setPos,1,0')
    world.send(2, b'KRS,setPos,1,0')
    start = world.time
    run(world, start + 0.3)
    assert world.grid_positions()[3] == (1, 1, 0)
    address, t = world.modules[2].receivers['r']
    assert address == 3 and t > start


def test_heartbeat_makes_online():
    world = make_world()
    assert not any(m.online for m in world.modules.values())
    run(world, 1.0)
    assert all(m.online for m in world.modules.values())


def test_unknown_module():
    world = make_world()
    assert not world.send(5, b'KRS,setPos,1,10')
    with pytest.raises(ValueError):
        world.set_grid_positions({5: (0, 0, 0)})


def test_set_grid_positions():
    world = make_world()
    world.set_grid_positions({2: (0, 0, 1)})
    assert world.grid_positions()[2] == (0, 0, 1)
    run(world, 0.2)
    assert world.modules[1].receivers['u'][0] == 2


def test_load_layout(tmp_path):
    plan = tmp_path / 'plan.json'
    plan.write_text(json.dumps({'initial': {'0': [0, 0, 0], '1': [0, 1, 0]}, 'steps': []}))
    assert load_layout(str(plan)) == {0: (0, 0, 0), 1: (0, 1, 0)}
    layout = tmp_path / 'layout.yaml'
    layout.write_text('0: [0, 0, 0]\n3: [0, 0, 1]\n')
    assert load_layout(str(layout)) == {0: (0, 0, 0), 3: (0, 0, 1)}


def push_world(objects, **kwargs):
    # 下の段 1, 2, 3 の上を 4 が +x に滑り、下の段の上の物を押す
    layout = {1: (0, 0, 0), 2: (1, 0, 0), 3: (2, 0, 0), 4: (0, 0, 1)}
    world = make_world(layout, objects=objects, **kwargs)
    for module in (1, 2, 3):
        world.send(module, b'KRS,setPos,0,0')
    world.send(4, b'KRS,setPos,3,10')  # 4 の d 面。1 が 4 に対して -x に動く = 4 が +x に動く
    return world


def test_sliding_module_pushes_object():
    world = push_world([(1, 0, 1)])
    run(world, 2.0)
    assert world.positions()[4][0] == pytest.approx(0.02, abs=1e-6)
    assert world.object_positions()[0] == pytest.approx((EDGE + 0.02, 0.0, EDGE), abs=1e-6)


def test_object_in_front_of_object_blocks_push():
    world = push_world([(1, 0, 1), (2, 0, 1)])
    before = world.positions()[4] - world.positions()[1]
    run(world, 2.0)
    assert np.allclose(world.positions()[4] - world.positions()[1], before, atol=1e-6)


def test_unsupported_object_falls_to_floor():
    world = make_world({1: (0, 0, 0)}, objects=[(3, 0, 2)])
    run(world, 2.0)
    assert world.object_positions()[0][2] == pytest.approx(0.0, abs=1e-6)


def test_pinched_object_does_not_fall_when_stopped():
    layout = {1: (0, 0, 0), 2: (0, 0, 1), 3: (2, 0, 0), 4: (2, 0, 1)}
    world = make_world(layout, objects=[(1, 0, 1)])
    run(world, 2.0)
    assert world.object_positions()[0][2] == pytest.approx(EDGE)
