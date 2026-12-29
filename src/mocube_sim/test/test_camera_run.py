"""カメラで測った位置で動かし、荷重の遅れ・引っかかり・受からない赤外線があっても正しく終わるか."""

import json
import os

from mocube_planner.planar import PlanarPlanner
from mocube_sim.camera_sim import CameraSim
from mocube_sim.offline_run import OfflineRun
from mocube_sim.world import World
import numpy as np
import pytest

PLAN = os.path.join(os.path.dirname(__file__), '..', '..', 'mocube_planner', 'results',
                    'u_to_t_commands.json')
WORLD = {'up_speed_ratio': 0.65, 'command_delay': 0.15}

pytestmark = pytest.mark.skipif(not os.path.exists(PLAN), reason='計画の JSON が無い')


def make_run(camera, **world):
    return OfflineRun(PLAN, 1, snap_range=0.0, log=lambda _: None, camera=camera,
                      world_options={**WORLD, **world}, up_speed_ratio=0.855)


def test_plan_succeeds_with_the_camera_under_load():
    run = make_run({'stretch': 0.01})
    assert run.run() == (True, '')
    match, error, _, _ = run.compare()
    assert match and error < 0.006 and run.warnings == []


def test_plan_succeeds_with_warnings_when_ir_dies_after_the_start():
    run = make_run({})
    tick = run._tick

    def tick_without_ir(commands=()):
        if any(angle for _, _, angle in commands):
            run.world.dead_faces = {(i, face) for i in run.world.modules for face in 'urf'}
        tick(commands)
    run._tick = tick_without_ir
    assert run.run() == (True, '')
    assert run.compare()[0] and run.warnings


def test_jam_is_reported_soon():
    step = make_run(None).plan['steps'][1]
    module, target = step['module'], step['positions'][step['module']]
    run = make_run({}, jam=(module, 2, target[2] - 0.16))
    ok, message = run.run()
    assert not ok and message.startswith('2 手目') and '引っかかった' in message


def test_camera_sees_only_the_front_row_without_depth():
    world = World({1: (0, 0, 0), 2: (1, 0, 0), 3: (0, 1, 0)}, 0.1131, 0.0025705, 0.0)
    camera = CameraSim(world, latency=0.1, noise=0.0)
    seen = []
    for k in range(1, 21):
        world.advance(k * 0.02)
        seen += [(k * 0.02 - t, p) for t, p in camera.update()]
    assert seen and all(0.099 < late < 0.13 and set(p) == {1, 2} for late, p in seen)
    assert np.isnan(seen[0][1][2][1]) and seen[0][1][2][0] == pytest.approx(0.1131)


@pytest.mark.parametrize('camera', [None, {}])
@pytest.mark.parametrize('initial, target', [
    # ID1 だけが上がる手
    ({1: (0, 0, 0), 2: (-2, 0, 1), 3: (-2, 0, 0), 4: (-1, 0, 1), 5: (-1, 0, 0)},
     [(0, 1), (1, 1), (2, 1), (0, 0), (1, 0)]),
    # 床の 1 台の上で、ID1 を含む 4 台が滑る手
    ({1: (0, 0, 0), 2: (-1, 0, 0), 3: (1, 0, 0), 4: (2, 0, 0), 5: (0, 0, -1)},
     [(0, 1), (1, 1), (2, 1), (3, 1), (2, 0)]),
])
def test_moves_of_the_origin_module(tmp_path, camera, initial, target):
    plan = PlanarPlanner(initial).plan(target)
    assert len(plan['steps']) == 1
    path = tmp_path / 'plan.json'
    path.write_text(json.dumps(plan), encoding='utf-8')
    run = OfflineRun(str(path), 1, snap_range=0.0, log=lambda _: None, camera=camera,
                     world_options=WORLD, up_speed_ratio=0.65)
    assert run.run() == (True, '')
    match, error, _, _ = run.compare()
    # カメラが無いと、赤外線が受かり始める 0.1 マス手前で止まる
    assert match and error < (0.012 if camera is None else 0.006)
