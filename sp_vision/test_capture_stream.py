import ast
import base64
import json
import math
import subprocess
import sys
import time

import pytest

from sp_vision import capture_stream

import cv2
import numpy as np


@pytest.fixture(scope="module")
def remote():
    tree = ast.parse(capture_stream._REMOTE_CAPTURE, feature_version=(3, 8))
    namespace = {"__name__": "test_remote"}
    exec(compile(tree, "<remote capture>", "exec"), namespace)
    return namespace


def test_remote_picks_newest_image_and_nearest_complete_joint_state(remote):
    pair = remote["nearest_pair"]
    newest = (1_100_000_000, 1.0, "head", b"new")
    older = (1_090_000_000, 0.9, "head", b"old")
    past = (1_095_000_000, {"needed": 0.0})
    future = (1_101_000_000, {"needed": 0.0})
    missing_joint = (1_100_000_000, {})
    args = (0, 1.01, 1_110_000_000, 20_000_000, {"needed"})

    assert pair([newest, older], [past], *args) == (older, past)
    assert pair([newest, older], [past, future, missing_joint], *args) == (newest, future)
    assert pair([newest], [past], 0, 1.11, 1_110_000_000, 20_000_000, {"needed"}) == (newest, past)
    assert pair([newest], [future], newest[0], *args[1:]) is None
    assert pair([newest], [future], 0, 1.01, 2_200_000_000, 20_000_000, {"needed"}) is None


def test_remote_certifies_coverage_gaps_and_excursion(remote):
    stationary = remote["stationary_at"]
    states = [(index * 50_000_000, {"joint": math.radians(0.1)}) for index in range(14)]
    image_ns = 675_000_000
    near = (680_000_000, {"joint": math.radians(0.3)})

    result = stationary(states, image_ns, near, {"joint"})
    assert result[0] is True
    assert result[1:] == pytest.approx((600, 0.2))

    assert not stationary(states[2:], image_ns, near, {"joint"})[0]
    assert not stationary(states[:5] + states[7:], image_ns, near, {"joint"})[0]
    assert not stationary(states, image_ns, near, {"missing"})[0]
    assert not stationary(states, image_ns, (near[0], {"joint": math.radians(0.4)}), {"joint"})[0]


def make_stream(monkeypatch, child, *, timeout_s=1):
    real_popen = subprocess.Popen
    calls = []

    def start(command, **kwargs):
        calls.append(command)
        return real_popen([sys.executable, "-u", "-c", child], **kwargs)

    monkeypatch.setattr(capture_stream.subprocess, "Popen", start)
    stream = capture_stream.SshCaptureStream(
        "test-host", "/camera/test", ros_setup="/setup path/with ' quote",
        ros_domain_id=1, timeout_s=timeout_s, max_skew_ms=10, joint_names=("joint",),
    )
    return stream, calls


def test_stream_discards_backlog_and_reaps_the_only_process(monkeypatch):
    ok, encoded = cv2.imencode(".jpg", np.zeros((6, 8, 3), dtype=np.uint8))
    assert ok
    payloads = [
        {"image_stamp_ns": stamp, "joint_stamp_ns": stamp, "image_b64": base64.b64encode(encoded).decode(),
         "joints": {"joint": 0.0}, "frame_id": "camera", "stationary": True}
        for stamp in (1, 2, 3, 2)
    ]
    child = (
        "import sys\n"
        "sys.stderr.write('camera diagnostic\\n' * 10000)\n"
        "print('irrelevant SSH banner')\n"
        f"for payload in {payloads!r}:\n"
        "    import json\n"
        "    print('__FRAME__' + json.dumps(payload))\n"
        "sys.stdin.read()\n"
    )
    stream, calls = make_stream(monkeypatch, child, timeout_s=2)

    with stream:
        deadline = time.monotonic() + 1
        while stream._last_image_stamp_ns < 3 and time.monotonic() < deadline:
            time.sleep(0.01)
        latest = stream.latest()
        assert latest is not None
        frame, sample = latest
        assert frame.shape == (6, 8, 3)
        assert sample["image_stamp_ns"] == 3
        assert stream.latest() is None

    assert stream._process.returncode == 0
    assert len(calls) == 1
    assert all(not worker.is_alive() for worker in stream._reader_threads)


def test_stream_timeout_and_eof_are_reported_and_reaped(monkeypatch):
    stream, _ = make_stream(monkeypatch, "import sys; sys.stdin.read()", timeout_s=0.1)
    with pytest.raises(TimeoutError, match="synchronized"):
        capture_stream.capture_once(stream)
    assert stream._process.returncode == 0

    monkeypatch.undo()
    stream, _ = make_stream(monkeypatch, "raise SystemExit(1)")
    with pytest.raises(RuntimeError, match="SSH capture stream ended"):
        capture_stream.capture_once(stream)
    assert stream._process.returncode == 1


def test_capture_once_ignores_moving_frames_when_stationary_is_required():
    class Preview:
        timeout_s = 0.2
        closed = False

        def __init__(self):
            self.pairs = iter((("moving frame", {"stationary": False}),
                               ("settled frame", {"stationary": True})))

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            self.closed = True

        def latest(self):
            return next(self.pairs, None)

    stream = Preview()
    assert capture_stream.capture_once(stream, stationary=True)[0] == "settled frame"
    assert stream.closed
