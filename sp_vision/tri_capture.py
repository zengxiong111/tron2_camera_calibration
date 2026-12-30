"""Read one tightly synchronized three-camera RGB sample over SSH and ROS 2."""

from __future__ import annotations

import base64
import json
import math
import os
from pathlib import Path
import shlex
import subprocess

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

import cv2
import numpy as np


CAMERAS = ("head", "left_wrist", "right_wrist")
_PREFIX = b"__TRIPLET__"

# ROS 2 Foxy runs this program with Python 3.8. Use image and joint header
# times from the remote ROS graph and send only the selected group over SSH.
_REMOTE = r"""
import base64
from bisect import bisect_left
from collections import deque
import json
import math
import sys
import time


MAX_AGE_NS = 1_000_000_000


def choose_triplet(images, states, now_ns, limit_ns):
    joint_stream = sorted((sample for sample in states if abs(sample[0] - now_ns) <= MAX_AGE_NS),
                          key=lambda sample: sample[0])
    if not joint_stream:
        return None
    joint_times = [sample[0] for sample in joint_stream]
    candidates = {}
    for name, frames in images.items():
        paired = []
        fresh = sorted((sample for sample in frames if abs(sample[0] - now_ns) <= MAX_AGE_NS),
                       key=lambda sample: sample[0])
        for stamp, image in fresh:
            index = bisect_left(joint_times, stamp)
            nearest = min(joint_stream[max(0, index - 1):index + 1],
                          key=lambda sample: abs(sample[0] - stamp))
            if abs(nearest[0] - stamp) <= limit_ns:
                paired.append((stamp, image, nearest))
        if not paired:
            return None
        candidates[name] = paired

    timestamps = {name: [sample[0] for sample in samples]
                  for name, samples in candidates.items()}
    anchors = sorted({stamp for stamps in timestamps.values() for stamp in stamps}, reverse=True)
    for anchor in anchors:
        group = {}
        for name, stamps in timestamps.items():
            index = bisect_left(stamps, anchor)
            if index == len(stamps) or stamps[index] - anchor > limit_ns:
                break
            group[name] = candidates[name][index]
        if len(group) == len(images):
            return group
    return None


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def run(config):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState

    images = {name: deque(maxlen=30) for name in config["topics"]}
    states = deque(maxlen=1024)
    required = set(config["joint_names"])

    def capture_image(name):
        def receive(message):
            stamp = stamp_ns(message)
            if stamp > 0 and message.data:
                images[name].append((stamp, message))
        return receive

    def receive_state(message):
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            return
        joints = {name: position for name, position in zip(message.name, message.position)
                  if math.isfinite(position)}
        stamp = stamp_ns(message)
        if stamp > 0 and joints and required <= joints.keys():
            states.append((stamp, joints))

    rclpy.init(args=[])
    node = rclpy.create_node("sp_vision_native_tri_check")
    try:
        for name, topic in config["topics"].items():
            node.create_subscription(CompressedImage, topic, capture_image(name), qos_profile_sensor_data)
        node.create_subscription(JointState, config["joint_topic"], receive_state, qos_profile_sensor_data)
        deadline = time.monotonic() + config["timeout_s"]
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.05, max(0.0, deadline - time.monotonic())))
            if not all(images.values()) or not states:
                continue
            group = choose_triplet(images, states, time.time_ns(), config["max_skew_ns"])
            if group is None:
                continue
            result = {}
            for name, (image_stamp, image, (joint_stamp, joints)) in group.items():
                result[name] = {
                    "image_b64": base64.b64encode(image.data).decode("ascii"),
                    "image_stamp_ns": image_stamp,
                    "joint_stamp_ns": joint_stamp,
                    "frame_id": image.header.frame_id,
                    "joints": joints,
                }
            print("__TRIPLET__" + json.dumps(result, allow_nan=False), flush=True)
            return 0
        print("No fresh synchronized ROS 2 triplet: images={}, named joint states={}"
              .format({name: len(queue) for name, queue in images.items()}, len(states)), file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(run(json.loads(sys.argv[1])))
"""


def _decode_triplet(raw, max_skew_ns):
    output = [row[len(_PREFIX):] for row in raw.splitlines() if row.startswith(_PREFIX)]
    if len(output) != 1:
        raise ValueError("Expected one complete three-camera ROS 2 sample")
    data = json.loads(output[0])
    if not isinstance(data, dict) or set(data) != set(CAMERAS):
        raise ValueError("Native ROS 2 sample did not contain all three cameras")
    images, records = {}, {}
    for name in CAMERAS:
        record = data[name]
        if not isinstance(record, dict):
            raise ValueError(f"{name} has invalid ROS 2 frame metadata")
        image_ns, joint_ns = (record.get(key) for key in ("image_stamp_ns", "joint_stamp_ns"))
        if (any(type(stamp) is not int or stamp <= 0 for stamp in (image_ns, joint_ns))
                or abs(image_ns - joint_ns) > max_skew_ns):
            raise ValueError(f"{name} image and joint timestamps exceed the synchronization limit")
        payload = base64.b64decode(record.pop("image_b64"), validate=True)
        image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR) if payload else None
        if image is None:
            raise ValueError(f"{name} did not contain a decodable image")
        images[name] = image
        records[name] = dict(record, image_stamp_ms=image_ns / 1e6, joint_stamp_ms=joint_ns / 1e6,
                             timestamp_source="ros_header_ns")
    stamps = [record["image_stamp_ns"] for record in records.values()]
    if max(stamps) - min(stamps) > max_skew_ns:
        raise ValueError("Native ROS 2 camera timestamps exceed the synchronization limit")
    return images, records


def capture_triplet(
    host: str, topics: dict[str, str], *, joint_topic: str, ros_setup, ros_domain_id: int,
    timeout_s: float, max_skew_ms: float, identity_file=None, joint_names=(),
):
    """Capture one synchronized triplet with one read-only SSH process."""
    if not host or host.startswith("-"):
        raise ValueError("SSH host must be a hostname or configured SSH alias")
    if set(topics) != set(CAMERAS) or not all(topics.values()) or not joint_topic:
        raise ValueError("Native capture requires head, left wrist, right wrist, and joint topics")
    if not 0 < timeout_s <= 60 or not math.isfinite(max_skew_ms) or max_skew_ms <= 0:
        raise ValueError("Native capture requires a positive skew and timeout of at most 60 s")
    max_skew_ns = int(max_skew_ms * 1e6)
    settings = {
        "topics": topics, "joint_topic": joint_topic, "joint_names": list(joint_names),
        "timeout_s": timeout_s, "max_skew_ns": max_skew_ns,
    }
    script = (
        f"source {shlex.quote(str(ros_setup))} >&2"
        f" && export ROS_DOMAIN_ID={int(ros_domain_id)}"
        f" && exec python3 -u - {shlex.quote(json.dumps(settings))}"
    )
    command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
    if identity_file:
        identity = Path(identity_file).expanduser()
        if not identity.is_file():
            raise ValueError(f"capture.ssh_identity_file does not exist: {identity}")
        command.extend(["-o", "IdentitiesOnly=yes", "-i", str(identity)])
    command.extend(["--", host, "bash --noprofile --norc -c " + shlex.quote(script)])
    try:
        completed = subprocess.run(command, input=_REMOTE.encode(), capture_output=True,
                                   timeout=timeout_s + 7, check=False)
    except subprocess.TimeoutExpired as error:
        raise TimeoutError("Native three-camera capture exceeded its SSH timeout") from error
    if completed.returncode:
        details = completed.stderr.decode(errors="replace").strip()
        message = details or f"SSH exited with code {completed.returncode}"
        if completed.returncode == 2 and "No fresh synchronized ROS 2 triplet" in details:
            raise TimeoutError(message)
        raise RuntimeError(f"Native three-camera capture failed: {message}")
    return _decode_triplet(completed.stdout, max_skew_ns)
