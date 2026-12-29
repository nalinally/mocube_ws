import io

import cv2
from mocube_vision.camera import find_camera, read_jpegs, Viewer, windows_path
from mocube_vision.microphone import align, BYTES, find_microphone, RATE
from mocube_vision.screen_recorder import capture_graph, parse_monitors, progress_seconds
import numpy as np
import pytest

LISTING = """[in#0 @ 0] "Integrated Camera" (video)
[in#0 @ 0] "Spedal 4K Camera " (video)
[in#0 @ 0] "マイク (Spedal 4K Camera  Mic)" (audio)
"""


def test_find_camera_keeps_the_trailing_space():
    assert find_camera(LISTING, 'spedal') == 'Spedal 4K Camera '
    with pytest.raises(LookupError):
        find_camera(LISTING, 'マイク')


def test_find_microphone():
    assert find_microphone(LISTING, 'spedal') == 'マイク (Spedal 4K Camera  Mic)'
    assert find_microphone(LISTING, 'integrated') is None


def test_sound_is_cut_and_padded_to_the_video():
    second = RATE * BYTES
    data = b'\1' * (3 * second)  # 時刻 10 から 13
    assert align(data, 10.0, 11.0, 12.5) == b'\1' * (3 * second // 2)
    assert align(data, 10.0, 9.0, 11.0) == bytes(second) + b'\1' * second
    assert align(data, 10.0, 12.0, 14.0) == b'\1' * second + bytes(second)


def test_read_jpegs_drops_a_cut_off_frame():
    head = b'--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: '
    stream = head + b'4\r\n\r\nab\ncd'[:9] + b'\r\n' + head + b'9\r\n\r\nabc'
    assert list(read_jpegs(io.BytesIO(stream))) == [b'ab\nc']


def test_windows_path():
    assert windows_path('/mnt/c/Users/a') == 'C:/Users/a'
    with pytest.raises(ValueError):
        windows_path('/home/a')


@pytest.mark.parametrize('key, visible, expected', [(ord('q'), 1, True), (-1, 0, False)])
def test_q_stops_and_closing_the_window_only_hides_it(monkeypatch, key, visible, expected):
    for name in ('namedWindow', 'resizeWindow', 'imshow', 'destroyAllWindows'):
        monkeypatch.setattr(cv2, name, lambda *a: None)
    monkeypatch.setattr(cv2, 'waitKey', lambda _: key)
    monkeypatch.setattr(cv2, 'getWindowProperty', lambda *a: visible)
    viewer = Viewer(recording=True)
    viewer.show(cv2.imencode('.jpg', np.zeros((90, 160, 3), np.uint8))[1].tobytes(), 0.0, 24.0)
    assert viewer.run(lambda: False) is expected
    assert viewer.shown == 1


def test_progress_seconds():
    assert progress_seconds('out_time_us=1500000\n') == 1.5
    assert progress_seconds('out_time_us=N/A\n') is None
    assert progress_seconds('frame=3\n') is None


def test_monitors_are_laid_out_as_on_the_desk():
    monitors = parse_monitors('0 0 1920 1200 0\r\n1920 0 1440 2560 1\r\nerror\r\n')
    assert monitors == [(0, 0, 1920, 1200, 0), (1920, 0, 1440, 2560, 1)]
    graph = capture_graph(monitors)
    assert 'output_idx=1:' in graph and 'transpose=clock[m1]' in graph
    assert 'layout=0_0|1920_0' in graph and 'scale' not in graph


def test_monitors_left_of_the_main_one_and_too_large_a_desk():
    graph = capture_graph([(0, 0, 3840, 2160, 0), (-1920, -100, 1920, 1080, 0)])
    assert 'layout=1920_100|0_0' in graph and graph.endswith('scale=4096:1606')


def test_one_or_unknown_monitor_is_recorded_as_before():
    assert capture_graph([]) == capture_graph([(0, 0, 1920, 1200, 0)])
    assert 'xstack' not in capture_graph([])
