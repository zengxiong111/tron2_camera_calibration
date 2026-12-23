"""Read synchronized compressed images and joint feedback over one SSH session."""

from __future__ import annotations

import base64
from collections import deque
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import threading
import time

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

import cv2
import numpy as np


_PREFIX = b"__FRAME__"
_MAX_LINE_BYTES = 8 * 1024 * 1024

# This program runs on ROS 2 Foxy hosts with Python 3.8. Stdout is reserved for
# complete, prefixed frame records. Closing SSH's stdin asks it to shut down.
_REMOTE_CAPTURE = r"""
import base64
from collections import deque
import json
import math
import select
import sys
import time


WINDOW_NS = 600_000_000
MAX_GAP_NS = 100_000_000
MAX_EXCURSION = math.radians(0.25)
MAX_IMAGE_AGE_NS = 1_000_000_000


def nearest_pair(images, states, last_image_ns, now, wall_ns, skew_limit_ns, names):
    complete = [(t, q) for t, q in states if names <= q.keys()]
    if not complete:
        return None
    newest_state_ns = max(t for t, _ in complete)
    for image in sorted(images, key=lambda point: point[0], reverse=True):
        stamp_ns, arrival, _, _ = image
        if stamp_ns <= last_image_ns or abs(wall_ns - stamp_ns) > MAX_IMAGE_AGE_NS:
            continue
        # Give the first joint sample after exposure a chance to arrive. Also
        # support a lower rate stream whose nearest state already arrived.
        if newest_state_ns < stamp_ns and now - arrival < 0.1:
            continue
        state = min(complete, key=lambda point: abs(point[0] - stamp_ns))
        if abs(state[0] - stamp_ns) <= skew_limit_ns:
            return image, state
    return None


def stationary_at(states, image_ns, nearest, names):
    if not names:
        return True, None, None
    before_image = sorted((point for point in states if point[0] <= image_ns),
                          key=lambda point: point[0])
    if not before_image or image_ns - before_image[-1][0] > MAX_GAP_NS:
        return False, None, None
    latest_start = before_image[-1][0] - WINDOW_NS
    first_index = next((i for i in range(len(before_image) - 1, -1, -1)
                        if before_image[i][0] <= latest_start), None)
    if first_index is None:
        return False, None, None
    window = before_image[first_index:]
    coverage_ms = (window[-1][0] - window[0][0]) / 1e6
    gaps = (b[0] - a[0] for a, b in zip(window, window[1:]))
    if any(gap > MAX_GAP_NS for gap in gaps):
        return False, coverage_ms, None
    if nearest[0] > image_ns:
        window.append(nearest)
    if any(not names <= q.keys() for _, q in window):
        return False, coverage_ms, None
    excursion = max(max(q[name] for _, q in window) - min(q[name] for _, q in window)
                    for name in names)
    return excursion <= MAX_EXCURSION, coverage_ms, math.degrees(excursion)


def stamp(message):
    value = message.header.stamp
    return value.sec * 1_000_000_000 + value.nanosec


def stream(options):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState

    images = deque(maxlen=5)
    states = deque(maxlen=1024)
    names = set(options["joint_names"])

    def image_callback(message):
        image_ns = stamp(message)
        if image_ns > 0 and message.data:
            images.append((image_ns, time.monotonic(), message.header.frame_id, message.data))

    def state_callback(message):
        state_ns = stamp(message)
        if state_ns > 0:
            joints = {name: position for name, position in zip(message.name, message.position)
                      if math.isfinite(position)}
            states.append((state_ns, joints))

    rclpy.init()
    node = rclpy.create_node("sp_vision_capture_stream")
    try:
        node.create_subscription(CompressedImage, options["topic"], image_callback, qos_profile_sensor_data)
        node.create_subscription(JointState, options["joint_topic"], state_callback, qos_profile_sensor_data)
        last_image_ns = 0
        last_sent = 0.0
        last_pair = time.monotonic()
        interval = 1.0 / options["fps"]
        while rclpy.ok() and not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_pair > options["timeout_s"]:
                raise TimeoutError("No fresh synchronized pair: buffered images={}, joint states={}"
                                   .format(len(images), len(states)))
            if now - last_sent < interval:
                continue
            pair = nearest_pair(images, states, last_image_ns, now, time.time_ns(),
                                options["skew_limit_ns"], names)
            if pair is None:
                continue
            (image_ns, _, frame_id, data), nearest = pair
            joint_ns, joints = nearest
            settled, coverage_ms, excursion_deg = stationary_at(states, image_ns, nearest, names)
            print("__FRAME__" + json.dumps({
                "image_b64": base64.b64encode(data).decode("ascii"),
                "image_stamp_ns": image_ns,
                "joint_stamp_ns": joint_ns,
                "frame_id": frame_id,
                "joints": joints,
                "state_skew_ms": abs(image_ns - joint_ns) / 1e6,
                "stationary": settled,
                "stationary_window_ms": coverage_ms,
                "stationary_max_excursion_deg": excursion_deg,
            }), flush=True)
            last_image_ns = image_ns
            last_sent = last_pair = time.monotonic()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    stream(json.loads(sys.argv[1]))
"""


def _decode_frame(payload):
    sample = json.loads(payload)
    if (not isinstance(sample, dict)
            or not isinstance(sample.get("frame_id"), str)
            or not isinstance(sample.get("joints"), dict)
            or not isinstance(sample.get("stationary"), bool)
            or any(type(sample.get(name)) is not int or sample[name] <= 0
                   for name in ("image_stamp_ns", "joint_stamp_ns"))):
        raise ValueError("invalid image/joint metadata")
    jpeg = base64.b64decode(sample.pop("image_b64"), validate=True)
    if not jpeg:
        raise ValueError("empty compressed image")
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("compressed image could not be decoded")
    return image, sample


class SshCaptureStream:
    """Own a single SSH subscriber and expose the newest unseen frame."""

    def __init__(
        self, host, topic, *, ros_setup, ros_domain_id, timeout_s, max_skew_ms,
        identity_file=None, joint_names=(), fps=8, joint_topic="/joint_states",
    ):
        self.timeout_s = float(timeout_s)
        skew_ms = float(max_skew_ms)
        fps = float(fps)
        if not 0 < self.timeout_s <= 60 or not math.isfinite(skew_ms) or skew_ms <= 0:
            raise ValueError("stream timeout and state skew must be positive, with timeout at most 60 s")
        if not 5 <= fps <= 10:
            raise ValueError("stream preview rate must be between 5 and 10 Hz")
        if not host or host.startswith("-"):
            raise ValueError("SSH host must be a hostname or configured SSH alias")
        settings = {
            "topic": topic,
            "joint_topic": joint_topic,
            "joint_names": list(joint_names),
            "skew_limit_ns": int(skew_ms * 1e6),
            "timeout_s": self.timeout_s,
            "fps": fps,
        }
        script = (
            f"source {shlex.quote(str(ros_setup))} >&2"
            f" && export ROS_DOMAIN_ID={int(ros_domain_id)}"
            f" && exec python3 -u -c {shlex.quote(_REMOTE_CAPTURE)} {shlex.quote(json.dumps(settings))}"
        )
        self._command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                         "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2"]
        if identity_file:
            identity = Path(identity_file).expanduser()
            if not identity.is_file():
                raise ValueError(f"capture.ssh_identity_file does not exist: {identity}")
            self._command.extend(["-o", "IdentitiesOnly=yes", "-i", str(identity)])
        self._command.extend(["--", host, "bash --noprofile --norc -c " + shlex.quote(script)])
        self._lock = threading.Lock()
        self._stopping = threading.Event()
        self._stderr = deque(maxlen=12)
        self._process = None
        self._reader_threads = ()
        self._last_received = None
        self._last_image_stamp_ns = 0
        self._latest = None
        self._error = None

    def __enter__(self):
        if self._last_received is not None:
            raise RuntimeError("SSH capture stream can only be started once")
        self._process = subprocess.Popen(
            self._command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )
        self._last_received = time.monotonic()
        try:
            self._reader_threads = (
                threading.Thread(target=self._read_stderr, daemon=True),
                threading.Thread(target=self._read_frames, daemon=True),
            )
            for worker in self._reader_threads:
                worker.start()
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *exc):
        self.close()

    def _read_stderr(self):
        with self._process.stderr as stream:
            while raw := stream.readline(2048):
                with self._lock:
                    self._stderr.append(raw.decode(errors="replace").strip())

    def _read_frames(self):
        failure = "SSH capture stream ended"
        try:
            with self._process.stdout as stream:
                while not self._stopping.is_set():
                    line = stream.readline(_MAX_LINE_BYTES + 1)
                    if not line:
                        break
                    if len(line) > _MAX_LINE_BYTES:
                        raise ValueError("frame record exceeds the stream size limit")
                    if not line.startswith(_PREFIX):
                        continue
                    if not line.endswith(b"\n"):
                        raise ValueError("incomplete frame record")
                    frame, sample = _decode_frame(line[len(_PREFIX):])
                    received = time.monotonic()
                    sample["received_monotonic"] = received
                    with self._lock:
                        if sample["image_stamp_ns"] > self._last_image_stamp_ns:
                            self._latest = frame, sample
                            self._last_image_stamp_ns = sample["image_stamp_ns"]
                            self._last_received = received
        except (OSError, TypeError, ValueError, KeyError, cv2.error) as error:
            failure = f"Invalid SSH capture stream: {error}"
        finally:
            if not self._stopping.is_set():
                with self._lock:
                    self._error = failure

    def _details(self):
        return "\n".join(line for line in self._stderr if line)

    def latest(self):
        """Return one new (BGR image, sample) pair or None without waiting."""
        if self._last_received is None or self._stopping.is_set():
            raise RuntimeError("SSH capture stream is not open")
        with self._lock:
            recent = time.monotonic() - self._last_received < self.timeout_s
            if self._latest is not None and recent:
                pair, self._latest = self._latest, None
                return pair
            if self._error:
                detail = self._details()
                raise RuntimeError(f"{self._error}: {detail}" if detail else self._error)
            if not recent:
                detail = self._details()
                message = "Timed out waiting for a fresh synchronized camera image and joint state"
                raise TimeoutError(f"{message}: {detail}" if detail else message)
            return None

    def close(self):
        """Close the channel and reap the local SSH process."""
        self._stopping.set()
        process = self._process
        if process is None:
            return
        try:
            process.stdin.close()
        except OSError:
            pass
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for index, pipe in enumerate((process.stderr, process.stdout)):
            if index < len(self._reader_threads) and self._reader_threads[index].ident is not None:
                self._reader_threads[index].join(timeout=1)
            else:
                pipe.close()


def capture_once(stream, *, stationary=False):
    """Return a single fresh pair, optionally requiring a quiet arm/head window."""
    with stream:
        deadline = time.monotonic() + stream.timeout_s
        while (remaining := deadline - time.monotonic()) > 0:
            pair = stream.latest()
            if pair is not None and (not stationary or pair[1]["stationary"]):
                return pair
            time.sleep(min(remaining, 0.02))
    criterion = "stationary synchronized" if stationary else "synchronized"
    raise TimeoutError(f"Timed out waiting for a {criterion} camera frame")
