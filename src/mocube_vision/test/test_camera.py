import io

from mocube_vision.camera import find_camera, read_jpegs, windows_path
import pytest

LISTING = """[in#0 @ 0] "Integrated Camera" (video)
[in#0 @ 0] "Spedal 4K Camera " (video)
[in#0 @ 0] "マイク (Spedal 4K Camera  Mic)" (audio)
"""


def test_find_camera_keeps_the_trailing_space():
    assert find_camera(LISTING, 'spedal') == 'Spedal 4K Camera '
    with pytest.raises(LookupError):
        find_camera(LISTING, 'マイク')


def test_read_jpegs_drops_a_cut_off_frame():
    head = b'--ffmpeg\r\nContent-type: image/jpeg\r\nContent-length: '
    stream = head + b'4\r\n\r\nab\ncd'[:9] + b'\r\n' + head + b'9\r\n\r\nabc'
    assert list(read_jpegs(io.BytesIO(stream))) == [b'ab\nc']


def test_windows_path():
    assert windows_path('/mnt/c/Users/a') == 'C:/Users/a'
    with pytest.raises(ValueError):
        windows_path('/home/a')
