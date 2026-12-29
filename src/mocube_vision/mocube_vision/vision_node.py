"""LiveTracker を ROS につなぐ. camera と video_player が使う."""

import threading

import cv2
from mocube_vision.live_tracker import LiveTracker
import numpy as np


class VisionPublisher:
    """
    コマを受けて別のスレッドで測り、/vision/positions に出す.

    測るのが間に合わないコマは飛ばすので、取り込みや表示を待たせない。
    """

    def __init__(self, node):
        from mocube_msgs.msg import ModuleStates, VisionPosition, VisionPositions
        self._types = VisionPosition, VisionPositions
        self._node = node
        self.tracker = LiveTracker(log=node.get_logger().info)
        self._publisher = node.create_publisher(VisionPositions, 'vision/positions', 10)
        self._subscription = node.create_subscription(
            ModuleStates, 'module_states', self._on_states, 10)
        self.measured = 0
        self._latest = None
        self._new = threading.Condition()
        self._closing = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _on_states(self, msg):
        self.tracker.set_states({
            m.id: (m.position.x, m.position.y, m.position.z) for m in msg.modules if m.localized})

    def put(self, t, frame, steady=None):
        """時刻 t のコマを渡す. frame は JPEG の bytes か、画像. steady は飛ばない時計での時刻 (なければ t)."""
        with self._new:
            self._latest = (t, frame, t if steady is None else steady)
            self._new.notify()

    def close(self):
        with self._new:
            self._closing = True
            self._new.notify()
        self._thread.join(timeout=5.0)

    def _run(self):
        while True:
            with self._new:
                self._new.wait_for(lambda: self._latest or self._closing)
                if self._closing:
                    return
                (t, frame, steady), self._latest = self._latest, None
            if isinstance(frame, bytes):
                gray = cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_GRAYSCALE)
            else:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
            if gray is not None:
                self._publish(t, self.tracker.process(steady, gray))

    def _publish(self, t, poses):
        if not poses:
            return
        one, many = self._types
        msg = many(t=float(t))
        places = self.tracker.positions(poses)
        for i, pose in sorted(poses.items()):
            item = one(id=i, angle_deg=pose.angle, score=pose.score)
            item.position.x, item.position.y, item.position.z = map(float, places[i])
            msg.positions.append(item)
        self._publisher.publish(msg)
        self.measured += 1
