import cv2
from mocube_vision.track_video import frames
import numpy as np
import pytest


def test_frames_use_the_arrival_times_next_to_the_video(tmp_path):
    path = str(tmp_path / 'a.avi')
    video = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), 30, (64, 64))
    for i in range(10):
        video.write(np.full((64, 64, 3), i * 20, np.uint8))
    video.release()
    rows = ''.join(f'{i},{1000 + i * 0.1:.4f}\n' for i in range(10))
    (tmp_path / 'a.csv').write_text('frame,unix_time\n' + rows)
    seen = list(frames(path, 0.25, 0.65))
    assert [t for t, _ in seen] == pytest.approx([0.3, 0.4, 0.5, 0.6])
    assert [image.mean() for _, image in seen] == pytest.approx([60, 80, 100, 120], abs=3)
