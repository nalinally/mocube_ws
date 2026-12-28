from mocube_sim.rviz_window import (
    load_window,
    on_screen,
    parse_monitors,
    parse_window,
    save_window,
    with_geometry,
)

XRANDR = """Screen 0: minimum 320 x 200, current 3360 x 2560, maximum 32767 x 32767
XWAYLAND0 connected 1920x1200+0+0 (normal left inverted right x axis y axis) 0mm x 0mm
XWAYLAND1 connected 1440x2560+1920+0 (normal left inverted right x axis y axis) 336mm x 597mm
"""
XWININFO = """
  Absolute upper-left X:  2106
  Absolute upper-left Y:  1327
  Relative upper-left X:  38
  Relative upper-left Y:  59
  Width: 1000
  Height: 700
  Map State: IsViewable
"""
WINDOW = {'X': 2100, 'Y': 1300, 'Width': 1000, 'Height': 700}


def test_parse():
    assert parse_monitors(XRANDR) == [(0, 0, 1920, 1200), (1920, 0, 1440, 2560)]
    assert parse_window(XWININFO) == WINDOW
    assert parse_window(XWININFO.replace('IsViewable', 'IsUnMapped')) is None
    assert parse_window('') is None


def test_position_is_dropped_when_its_monitor_is_gone():
    monitors = parse_monitors(XRANDR)
    config = {'Panels': [], 'Window Geometry': {'Width': 1200, 'Height': 800}}
    assert on_screen(WINDOW, monitors)
    assert with_geometry(config, WINDOW, monitors)['Window Geometry'] == WINDOW
    assert with_geometry(config, WINDOW, monitors[:1])['Window Geometry'] == {
        'Width': 1000, 'Height': 700}
    assert config['Window Geometry'] == {'Width': 1200, 'Height': 800}


def test_saved_window(tmp_path):
    path = str(tmp_path / 'window.json')
    assert load_window(path) is None
    save_window(path, WINDOW)
    assert load_window(path) == WINDOW
    with open(path, 'w') as f:
        f.write('{"X": 1')
    assert load_window(path) is None
