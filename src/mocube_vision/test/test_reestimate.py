from types import SimpleNamespace as Message

from mocube_msgs.msg import ServoCommand
from mocube_vision.reestimate import largest_difference, recorded_origin, reestimate
import pytest


def modules(t, receivers=()):
    return (t, 'modules', Message(modules=[
        Message(id=i, online=True, receivers=[
            Message(face=face, address=address, t=t) for who, face, address in receivers
            if who == i]) for i in (1, 2)]))


def states(t, positions):
    return (t, 'module_states', Message(modules=[
        Message(id=i, localized=True, position=Message(x=p[0], y=p[1], z=p[2]))
        for i, p in positions.items()]))


def test_origin_is_the_module_that_stays_at_zero():
    messages = [states(0.0, {1: (0.1, 0.0, 0.0), 2: (0.0, 0.0, 0.0)}),
                states(1.0, {1: (0.0, 0.0, 0.0), 2: (0.1131, 0.0, 0.0)})]
    assert recorded_origin(messages) == 1


def test_reestimates_from_commands_between_messages():
    command = ServoCommand(module_id=1, servo=2, mode=ServoCommand.POSITION, angle=-10.0)
    stop = ServoCommand(module_id=1, servo=2, mode=ServoCommand.POSITION, angle=0.0)
    messages = [modules(10.0, [(1, 'f', 2)]),
                (10.5, 'servo_commands', Message(commands=[command])),
                (11.5, 'servo_commands', Message(commands=[stop])), modules(12.0)]
    result, _ = reestimate(messages, up_speed_ratio=1.0, origin_id=1)
    moved = abs(result[2][-1, 1:] - result[2][0, 1:]).max() * 1000
    assert moved == pytest.approx(25.7, abs=0.6)
    assert largest_difference(result[2], result[2]) == 0.0
