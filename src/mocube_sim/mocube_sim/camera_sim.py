"""カメラでの位置測定 (mocube_vision) の代わり. 本当の位置から、遅れと誤差のある測定を作る. ROS に依存しない."""

import numpy as np


class CameraSim:
    """
    /vision/positions と同じ中身を作る.

    いちばん手前の列 (y がいちばん小さい) だけが見え、奥行き (y) は nan になる。
    """

    def __init__(self, world, period=1 / 24, latency=0.1, noise=0.0002, stretch=0.0,
                 visible=lambda t: True, seed=0):
        """
        パラメータ.

        latency: 撮ってから測定が届くまでの時間 [s]
        noise: 1 コマごとのばらつき [m]
        stretch: 格子の合わせ方の誤差。初めの位置から 1 m 離れるごとに、測定がこれだけ [m] ずれる
        visible: 時刻 [s] を受けて、カメラが見えているかを返す
        """
        self._world, self._period, self._latency = world, period, latency
        self._noise, self._stretch, self._visible = noise, stretch, visible
        self._random = np.random.default_rng(seed)
        self._start = world.positions()
        self._next = world.time
        self._queue = []

    def update(self):
        """世界の時刻まで進め、届いた測定 [(撮った時刻, {ID: (x, y, z) [m]}), ...] を返す."""
        now = self._world.time
        if now >= self._next:
            self._next = max(self._next + self._period, now)
            if self._visible(now):
                self._queue.append((now, self._measure()))
        arrived = []
        while self._queue and self._queue[0][0] <= now - self._latency:
            arrived.append(self._queue.pop(0))
        return arrived

    def _measure(self):
        positions = self._world.positions()
        front = min(p[1] for p in positions.values())
        measured = {}
        for i, p in positions.items():
            if p[1] < front + 0.5 * self._world.edge_length:
                p = p + self._stretch * (p - self._start[i])
                p = p + self._random.normal(0.0, self._noise, 3)
                measured[i] = (float(p[0]), float('nan'), float(p[2]))
        return measured
