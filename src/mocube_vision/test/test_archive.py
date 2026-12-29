import os

from mocube_vision import archive
import pytest


@pytest.fixture
def files(tmp_path, monkeypatch):
    drive = tmp_path / 'drive'
    drive.mkdir()
    video = tmp_path / 'a_20261229_110000.mkv'
    video.write_bytes(b'raw')
    video.with_suffix('.csv').write_text('frame,unix_time\n0,1.0\n1,1.1\n')
    monkeypatch.setattr(archive, 'compress', lambda v, o: open(o, 'wb').write(b'small'))
    monkeypatch.setattr(archive, 'frame_count', lambda v: 2)
    monkeypatch.setattr(archive, 'wait_uploaded', lambda paths: None)
    return str(video), str(drive)


def test_removes_the_original_only_after_everything_is_checked(files):
    video, drive = files
    sound = os.path.splitext(video)[0] + '.wav'
    with open(sound, 'wb') as f:
        f.write(b'sound')
    archive.archive(video, drive, log=lambda _: None)
    assert not os.path.exists(video) and not os.path.exists(sound)
    assert sorted(os.listdir(drive)) == ['a_20261229_110000.csv', 'a_20261229_110000.mp4']


@pytest.mark.parametrize('problem', ['frames', 'upload', 'exists'])
def test_keeps_the_original_if_anything_is_wrong(files, monkeypatch, problem):
    video, drive = files

    def fail(_):
        raise archive.ArchiveError('x')
    if problem == 'frames':
        monkeypatch.setattr(archive, 'frame_count', lambda v: 1)
    elif problem == 'upload':
        monkeypatch.setattr(archive, 'wait_uploaded', fail)
    else:
        with open(os.path.join(drive, 'a_20261229_110000.mp4'), 'wb') as f:
            f.write(b'other')
    with pytest.raises(archive.ArchiveError):
        archive.archive(video, drive, log=lambda _: None)
    assert os.path.exists(video)
    if problem == 'exists':
        with open(os.path.join(drive, 'a_20261229_110000.mp4'), 'rb') as f:
            assert f.read() == b'other'


def test_waits_until_drive_gives_a_real_id():
    ids = iter(['', 'local-1', '1abc'])
    archive.wait_uploaded(['x'], read_id=lambda _: next(ids), sleep=lambda _: None)
    with pytest.raises(archive.ArchiveError):
        archive.wait_uploaded(['x'], timeout=-1, read_id=lambda _: 'local-1')


def test_pending_list(tmp_path, monkeypatch):
    monkeypatch.setattr(archive, 'STATE', str(tmp_path))
    monkeypatch.setattr(archive, 'PENDING', str(tmp_path / 'list.txt'))
    for name in ('a', 'b', 'a'):
        archive.reserve(name)
    archive.forget('a')
    assert archive.pending() == ['b']
