"""The colour camera, subscribed only while a photo is wanted.

Real dog 24 Nov: /camera/color/image_raw/compressed (~19 Mbit/s at 30 Hz) had two subscribers
(crossing_manager and mission_runner), each its own DDS participant, so ~38 Mbit/s crossed the
NUC -> VC link (capped ~92 Mbit/s, 72 in use) and starved /imu/data. Now a node subscribes when a
caller asks for a frame (the curtain check, a scene photo or QR read) and drops the subscription
after `linger` s with no request. LITE3_CAMERA_ON_DEMAND=false keeps it subscribed all run.
"""
import os
import threading
import time

ON_DEMAND = os.environ.get('LITE3_CAMERA_ON_DEMAND', 'true').lower() not in ('false', '0', 'no')


class CameraFeed:
    def __init__(self, node, topic, callback_group=None, linger=8.0):
        self.node, self.topic, self.cb, self.linger = node, topic, callback_group, linger
        self.latest = None              # (monotonic time, msg)
        self.sub = None
        self.last_want = 0.0
        self.lock = threading.Lock()
        if not ON_DEMAND:
            self._subscribe()
        else:
            node.create_timer(1.0, self._maybe_drop, callback_group=callback_group)

    def _subscribe(self):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage, Image
        with self.lock:
            if self.sub is not None:
                return
            self.sub = self.node.create_subscription(
                # (/scene/frame is scene_agnes's CompressedImage copy: as an Image subscription
                # it never got a frame, real dog 26 Nov fullB1/stairs1 "no camera image" at every
                # CURTAIN_CHECK / STAIRS_CHECK)
                CompressedImage if self.topic.endswith(('compressed', '/scene/frame')) else Image,
                self.topic,
                lambda m: setattr(self, 'latest', (time.monotonic(), m)),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                callback_group=self.cb)

    def _maybe_drop(self):
        with self.lock:
            if self.sub is None or time.monotonic() - self.last_want < self.linger:
                return
            try:
                self.node.destroy_subscription(self.sub)
            except Exception:
                pass
            self.sub = None
            self.latest = None

    def want(self):
        """Start (or keep) the subscription: call a little before a photo is needed."""
        self.last_want = time.monotonic()
        self._subscribe()

    def get(self, max_age=1.0, wait=2.0):
        """(time, msg) of a frame newer than max_age s, waiting up to `wait` s for one after
        subscribing; None if none came."""
        self.want()
        end = time.monotonic() + wait
        while True:
            got = self.latest
            if got is not None and time.monotonic() - got[0] <= max_age:
                return got
            if time.monotonic() >= end:
                return got if got is not None and time.monotonic() - got[0] <= max_age else None
            time.sleep(0.05)
