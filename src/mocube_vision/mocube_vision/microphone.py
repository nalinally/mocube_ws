"""
カメラのマイクの音を、映像とは別の ffmpeg で録り、映像の最初のコマに頭をそろえた .wav に書く.

映像と同じ ffmpeg で録ると、音に合わせて映像の読み取りが待たされ、4K の映像が毎秒 25 コマから 6 コマに落ちる
(2026-12-29 に確認)。音がうまく録れなくても、映像には影響させない。
"""

import re
import subprocess
import threading
import time
import wave

RATE = 48000
BYTES = 2  # 16 bit、モノラル


def find_microphone(listing, text):
    """Ffmpeg のデバイス一覧から、名前に text を含むマイクの正式な名前を返す. 無ければ None."""
    for name in re.findall(r'"([^"]*)" \(audio\)', listing):
        if text.lower() in name.lower():
            return name
    return None


def align(data, begun, start, end):
    """
    時刻 begun から始まる音 data を、start から end までの長さにする.

    足りない所は無音にする。時刻の単位は [s]。
    """
    wanted = round((end - start) * RATE) * BYTES
    skip = round((start - begun) * RATE) * BYTES
    data = data[skip:] if skip >= 0 else bytes(-skip) + data
    return data[:wanted] + bytes(max(0, wanted - len(data)))


class Microphone:
    """作るとすぐに録り始める. save で止めて書く."""

    def __init__(self, ffmpeg, name):
        self._data = bytearray()
        self._begun = None  # 音の始まりの時刻 (time.monotonic)
        self._process = subprocess.Popen(
            [ffmpeg, '-hide_banner', '-loglevel', 'error', '-f', 'dshow',
             '-audio_buffer_size', '50', '-sample_rate', str(RATE), '-channels', '1',
             '-i', f'audio={name}', '-f', 's16le', '-flush_packets', '1', 'pipe:1'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd='/mnt/c', start_new_session=True)
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self):
        while True:
            chunk = self._process.stdout.read1(65536)
            if not chunk:
                return
            self._data += chunk
            # 届くのが遅れた分だけ遅く見えるので、いちばん早い見積もりをとる
            begun = time.monotonic() - len(self._data) / (RATE * BYTES)
            self._begun = begun if self._begun is None else min(self._begun, begun)

    def close(self):
        """録るのをやめる."""
        try:
            self._process.stdin.write(b'q')
            self._process.stdin.close()
        except OSError:
            pass
        self._thread.join(timeout=5.0)
        if self._thread.is_alive():
            self._process.kill()
            self._thread.join()
        self._process.wait()

    def save(self, path, start, end):
        """止めて、時刻 start から end まで (time.monotonic) を .wav に書く. 音が無ければ書かずに False."""
        self.close()
        if self._begun is None:
            return False
        with wave.open(path, 'wb') as f:
            f.setnchannels(1)
            f.setsampwidth(BYTES)
            f.setframerate(RATE)
            f.writeframes(align(bytes(self._data), self._begun, start, end))
        return True
