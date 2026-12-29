import cv2
from mocube_vision.track_video import frames
from mocube_vision.video_player import find_video, VideoReader
import numpy as np
import pytest


def make_video(tmp_path, name='a.avi'):
    path = str(tmp_path / name)
    video = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), 30, (64, 64))
    for i in range(10):
        video.write(np.full((64, 64, 3), i * 20, np.uint8))
    video.release()
    rows = ''.join(f'{i},{1000 + i * 0.1:.4f}\n' for i in range(10))
    (tmp_path / 'a.csv').write_text('frame,unix_time\n' + rows)
    return path


def test_frames_use_the_arrival_times_next_to_the_video(tmp_path):
    path = make_video(tmp_path)
    seen = list(frames(path, 0.25, 0.65))
    assert [t for t, _ in seen] == pytest.approx([0.3, 0.4, 0.5, 0.6])
    assert [image.mean() for _, image in seen] == pytest.approx([60, 80, 100, 120], abs=3)


def test_reader_returns_the_frame_seen_at_that_time(tmp_path):
    reader = VideoReader(make_video(tmp_path))
    assert reader.at(999.9) is None
    assert reader.at(1000.05).mean() == pytest.approx(0, abs=3)
    assert reader.at(1000.09) is None  # 同じコマ
    assert reader.at(1000.72).mean() == pytest.approx(140, abs=3)
    assert reader.at(1000.31).mean() == pytest.approx(60, abs=3)  # 前に戻る
    assert reader.at(1002.0) is None


def test_find_video_needs_the_frame_times(tmp_path):
    (tmp_path / 'x_1.mkv').write_text('')
    assert find_video('/bags/x_1.mcap', [str(tmp_path)]) is None
    (tmp_path / 'x_1.csv').write_text('')
    assert find_video('/bags/x_1.mcap', [str(tmp_path)]) == str(tmp_path / 'x_1.mkv')
