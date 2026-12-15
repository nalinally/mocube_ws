import os

from mocube_sim.bag_recorder import finalize, recording_dir, unique_path


def test_recording_dir():
    assert recording_dir('/b/20261215_170000_x.mcap') == '/b/.20261215_170000_x.recording'


def test_unique_path(tmp_path):
    path = str(tmp_path / 'a.mcap')
    assert unique_path(path) == path
    (tmp_path / 'a.mcap').write_text('')
    assert unique_path(path) == str(tmp_path / 'a_2.mcap')
    (tmp_path / 'a_2.mcap').write_text('')
    assert unique_path(path) == str(tmp_path / 'a_3.mcap')


def test_finalize_moves_single_file(tmp_path):
    output = str(tmp_path / 'run.mcap')
    record_dir = tmp_path / '.run.recording'
    record_dir.mkdir()
    (record_dir / '.run.recording_0.mcap').write_text('data')
    (record_dir / 'metadata.yaml').write_text('')
    assert finalize(str(record_dir), output) == output
    assert open(output).read() == 'data'
    assert not record_dir.exists()


def test_finalize_keeps_split_bag_as_directory(tmp_path):
    output = str(tmp_path / 'run.mcap')
    record_dir = tmp_path / '.run.recording'
    record_dir.mkdir()
    (record_dir / 'x_0.mcap').write_text('')
    (record_dir / 'x_1.mcap').write_text('')
    assert finalize(str(record_dir), output) == str(tmp_path / 'run')
    assert os.path.isdir(tmp_path / 'run')


def test_finalize_without_mcap(tmp_path):
    record_dir = tmp_path / '.run.recording'
    record_dir.mkdir()
    assert finalize(str(record_dir), str(tmp_path / 'run.mcap')) is None
    assert record_dir.exists()
