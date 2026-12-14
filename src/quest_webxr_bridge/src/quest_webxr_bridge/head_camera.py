"""Optional ROS camera preview, independent of the teleoperation clock."""

import io
import math
import time
from multiprocessing import Array, RawArray, RLock, Value
from typing import NamedTuple


CAMERA_TIMEOUT = 1.0
PANEL_DISTANCE = 1.5
PANEL_CENTER_Y = -0.05


class CameraFrame(NamedTuple):
    data: bytes
    width: int
    height: int
    sequence: int


class LatestCompressedFrame:
    """One bounded encoded frame shared by the ROS parent and Vuer child.

    A separate lock keeps image copies out of the hand/pose state lock. There
    is no frame queue: a slow viewer always skips to the latest camera frame.
    """

    def __init__(self, max_bytes=4 * 1024 * 1024):
        self.max_bytes = int(max_bytes)
        if self.max_bytes <= 0:
            raise ValueError("camera buffer capacity must be positive")
        self.lock = RLock()
        self.buffer = RawArray("B", self.max_bytes)
        # length, width, height; protected by self.lock, like sequence/time.
        self.size = Array("i", 3, lock=False)
        self.sequence = Value("Q", 0, lock=False)
        self.received_at = Value("d", 0.0, lock=False)

    def write(self, data, now=None):
        if not 0 < len(data) <= self.max_bytes:
            raise ValueError("compressed camera frame is empty or exceeds 4 MiB buffer")
        data = bytes(data)
        # Inspect the encoded header; do not decode pixels or re-encode JPEG.
        # Pillow is already a Vuer dependency and is imported only on use.
        from PIL import Image
        with Image.open(io.BytesIO(data)) as image:
            if image.format not in ("JPEG", "PNG"):
                raise ValueError("head camera preview requires JPEG or PNG")
            width, height = image.size
            if not (0 < width <= 8192 and 0 < height <= 8192):
                raise ValueError("head camera dimensions exceed preview limits")
            image.verify()
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(now):
            raise ValueError("camera receipt time must be finite")
        with self.lock:
            memoryview(self.buffer).cast("B")[:len(data)] = data
            self.size[:] = (len(data), width, height)
            self.received_at.value = now
            self.sequence.value += 1

    def metadata(self):
        with self.lock:
            return (self.sequence.value, self.received_at.value,
                    self.size[1], self.size[2])

    def read(self, after_sequence=0, now=None, timeout=CAMERA_TIMEOUT):
        now = time.monotonic() if now is None else float(now)
        with self.lock:
            sequence = self.sequence.value
            age = now - self.received_at.value
            if (sequence == 0 or sequence == after_sequence or
                    not 0.0 <= age <= timeout):
                return None
            length, width, height = self.size[:]
            data = bytes(memoryview(self.buffer).cast("B")[:length])
            return CameraFrame(data, width, height, sequence)


def validate_camera_settings(view_ratio, fps):
    if not math.isfinite(view_ratio) or not 0.0 < view_ratio <= 1.0:
        raise ValueError("head_camera_view_ratio must be in (0, 1]")
    if not math.isfinite(fps) or not 1.0 <= fps <= 60.0:
        raise ValueError("head_camera_fps must be in [1, 60]")


def panel_layout(aspect, view_ratio, half_tangents=(1.0, 1.0)):
    """Fit an undistorted panel inside the common visible region of both eyes.

    The ratio applies to projected width; very tall images are also height
    limited. half_tangents come from the live XR eye projection matrices.
    A conservative 90-degree view is used before the first XR frame arrives.
    """
    half_width, half_height = half_tangents
    width = 2.0 * PANEL_DISTANCE * half_width * view_ratio
    available_height = 2.0 * (
        PANEL_DISTANCE * half_height - abs(PANEL_CENTER_Y)
    ) * view_ratio
    height = min(width / aspect, available_height)
    # Existing gesture text stays at 1 m, above the farther video panel.
    hud_y = (PANEL_CENTER_Y + height / 2.0 + 0.13) / PANEL_DISTANCE
    return height, hud_y


class HeadCameraSubscriber:
    """Receive previews without waiting for a camera to appear at startup."""

    def __init__(self, frames, topic, fps):
        import rospy
        from sensor_msgs.msg import CompressedImage

        self.frames = frames
        self.period = 1.0 / fps
        self.last_received = -math.inf
        self.subscription = rospy.Subscriber(
            topic, CompressedImage, self._callback,
            queue_size=1, buff_size=2 * frames.max_bytes, tcp_nodelay=True,
        )
        rospy.loginfo("Head camera preview enabled: %s (up to %.1f FPS)", topic, fps)

    def _callback(self, message):
        import rospy

        now = time.monotonic()
        if now - self.last_received < self.period:
            return
        try:
            self.frames.write(message.data, now=now)
        except (OSError, ValueError, SyntaxError) as error:
            rospy.logwarn_throttle(5.0, "Head camera preview rejected a frame: %s", error)
            return
        self.last_received = now

    def close(self):
        self.subscription.unregister()
