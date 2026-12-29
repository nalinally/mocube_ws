from mocube_vision.undistort import corrected, crop_box, filters
import numpy as np


def test_center_stays_and_the_edge_spreads():
    assert np.allclose(corrected([0.0114, -0.0144]), [0.0114, -0.0144])
    assert corrected([1.0, 0.0])[0] > 1.1


def test_no_black_area_is_left():
    left, top, width = crop_box(16 / 9)
    border = np.array([(x, y * 9 / 16) for s in np.linspace(-1, 1, 400)
                       for x, y in ((s, -1), (s, 1), (-1, s), (1, s))])
    x, y = corrected(border).T
    inside = ((x > left + 1e-3) & (x < left + width - 1e-3)
              & (y > top + 1e-3) & (y < top + width * 9 / 16 - 1e-3))
    assert not inside.any() and width > 2.0


def test_output_size():
    assert filters(3840, 2160, 1920).endswith('scale=1920:1080:flags=lanczos')
