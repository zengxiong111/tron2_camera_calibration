import ast
import base64
import json
import subprocess

import pytest

from sp_vision import tri_capture

import cv2
import numpy as np


@pytest.fixture
def choose():
    module = ast.parse(tri_capture._REMOTE, feature_version=(3, 8))
    namespace = {"__name__": "test_remote"}
    exec(compile(module, "<native triplet>", "exec"), namespace)
    return namespace["choose_triplet"]


def test_requires_total_triplet_spread_and_nearest_states(choose):
    images = {
        "head": [(1_050_000_000, "head")],
        "left_wrist": [(1_025_000_000, "left")],
        "right_wrist": [(1_075_000_000, "right")],
    }
    states = [(stamp, {"joint": position}) for stamp, position in (
        (1_024_000_000, 1), (1_048_000_000, 2), (1_059_000_000, 3), (1_076_000_000, 4),
    )]
    assert choose(images, states, 1_090_000_000, 30_000_000) is None

    images["right_wrist"].append((1_054_000_000, "near-right"))
    group = choose(images, states, 1_090_000_000, 30_000_000)
    assert group["left_wrist"][2] == states[0]
    assert group["head"][2] == states[1]
    assert group["right_wrist"][1:] == ("near-right", states[2])


def test_rejects_stale_frames_and_frames_without_nearby_state(choose):
    images = {name: [(1_000_000_000, name)] for name in tri_capture.CAMERAS}
    assert choose(images, [(1_000_000_000, {"joint": 1})], 2_100_000_000, 30_000_000) is None
    assert choose(images, [(1_040_000_000, {"joint": 1})], 1_100_000_000, 30_000_000) is None


def test_native_capture_uses_one_ssh_and_preserves_exact_ros_stamps(monkeypatch):
    stamp = 1_700_000_000_000_123_000
    encoded, image = cv2.imencode(".jpg", np.zeros((4, 5, 3), dtype=np.uint8))
    assert encoded
    data = {name: {"image_b64": base64.b64encode(image).decode(), "image_stamp_ns": stamp + index,
                   "joint_stamp_ns": stamp + index + 10, "joints": {"joint": 1.0}, "frame_id": name}
            for index, name in enumerate(tri_capture.CAMERAS)}
    calls = []

    def run(command, **kwargs):
        calls.append(command)
        assert command[0] == "ssh" and "test-host" in command
        assert "ROS_DOMAIN_ID=3" in command[-1]
        assert 'config["joint_topic"]' in kwargs["input"].decode()
        output = b"banner\n__TRIPLET__" + json.dumps(data).encode() + b"\n"
        return subprocess.CompletedProcess(command, 0, stdout=output, stderr=b"")

    monkeypatch.setattr(tri_capture.subprocess, "run", run)
    images, records = tri_capture.capture_triplet(
        "test-host", {name: "/" + name for name in tri_capture.CAMERAS}, joint_topic="/joints",
        ros_setup="/test setup", ros_domain_id=3, timeout_s=1, max_skew_ms=30, joint_names=("joint",),
    )
    assert len(calls) == 1
    assert images["head"].shape == (4, 5, 3)
    assert records["right_wrist"]["image_stamp_ns"] == stamp + 2
    assert records["right_wrist"]["joint_stamp_ns"] == stamp + 12
    assert records["head"]["image_stamp_ms"] == stamp / 1e6
    assert records["head"]["timestamp_source"] == "ros_header_ns"
