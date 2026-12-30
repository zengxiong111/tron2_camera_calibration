"""Regression tests for opt-in head and wrist capture over the shared ROS 2 stream."""
from contextlib import nullcontext
from pathlib import Path

import cv2
import numpy as np
import pytest

from sp_vision import calibration as common, calibration_wrist as wrist
from sp_vision import capture_head_ros2 as head_ros, capture_session as capture


CONFIGS = Path(__file__).parent / "configs"


@pytest.mark.parametrize("camera, module, filename", [
    ("head", common, "head_config.example.json"),
    ("wrist", wrist, "wrist_left_config.example.json"),
    ("wrist", wrist, "wrist_config.example.json"),
])
def test_only_explicit_auto_enables_automatic_saving(camera, module, filename, tmp_path, monkeypatch):
    calls = []
    args = ["--config", str(CONFIGS / filename), "capture", "--session", str(tmp_path),
            "--append", "--count", "3"]
    def record(cfg, session, count, append, *, auto=False, **kwargs):
        calls.append(("auto" if auto else "manual", session, count, append))

    monkeypatch.setattr(module, "capture_command", record)
    monkeypatch.setattr(head_ros, "capture_command", lambda cfg, opts:
                        record(cfg, opts.session, opts.count, opts.append, auto=opts.auto))
    assert module.main(args) == 0
    assert module.main([*args, "--auto"]) == 0
    assert calls == [("manual", tmp_path, 3, True), ("auto", tmp_path, 3, True)]


@pytest.mark.parametrize("side,filename", [
    ("head", "head_config.example.json"),
    ("left", "wrist_left_config.example.json"),
    ("right", "wrist_config.example.json"),
])
def test_auto_views_round_trip_through_existing_readers(tmp_path, monkeypatch, side, filename):
    head = side == "head"
    module = common if head else wrist
    config = module.load_config(CONFIGS / filename)
    config["capture"]["host"] = "test-camera-host"
    config["capture"]["replace_on_complete"] = True
    requested = {}
    session = tmp_path / "session"
    session.mkdir()
    (session / "probe.json").write_text("keep")
    old = session / "view-009"
    old.mkdir()
    (old / "color.png").write_bytes(b"previous")

    def stream(host, topic, **kwargs):
        requested.update(host=host, topic=topic, **kwargs)
        return nullcontext()

    def save_one(config, session, count, append, auto, stream, build_frame, nominal_pose, *, intrinsics):
        assert auto
        names = config["robot"].get("ros2_joint_names")
        joints = config["robot"]["head_joint_names"] if head else names["left"] + names["right"]
        moving = joints if head else names[side]
        assert list(requested["joint_names"]) == moving
        assert requested["host"] == "test-camera-host"
        assert requested["topic"] == ("/camera/top/color/image_raw/compressed" if head
                                       else f"/camera/{side}/color/image_resized/compressed")
        sample = {"frame_id": "top_color_optical_frame" if head else f"{side}_color_optical_frame",
                  "joints": dict.fromkeys(joints, 0.), "stationary": True,
                  "image_stamp_ns": 20_000_000, "joint_stamp_ns": 19_000_000}
        image = np.zeros((72, 96, 3), np.uint8)
        if head:
            with pytest.raises(ValueError, match="frame ID"):
                build_frame(image, dict(sample, frame_id="wrong"))
        wrapped = capture._observe(config, image, sample, 0., build_frame, nominal_pose)
        assert wrapped.pose.shape == (4, 4)
        assert wrapped.metrics["accepted"]
        with capture._capture_storage(config, session, count, append, auto) as storage:
            storage.save(image, wrapped.frame, image)

    monkeypatch.setattr(head_ros if head else wrist, "SshCaptureStream", stream)
    monkeypatch.setattr(capture, "run_capture", save_one)
    monkeypatch.setattr(common, "detect_board", lambda *_: (np.zeros((70, 2)), {"accepted": True}))

    def run(config, session, count, append):
        if head:
            args = common.build_parser().parse_args(["capture", "--auto"])
            args.session, args.count, args.append = session, count, append
            head_ros.capture_command(config, args)
        else:
            wrist.capture_command(config, session, count, append, auto=True)

    run(config, session, 2, False)
    assert (old / "color.png").read_bytes() == b"previous"
    assert not (session / "view-001").exists()
    run(config, session, 1, False)
    assert not old.exists()
    assert (session / "probe.json").read_text() == "keep"
    image, frame, _, _ = common.load_view(session / "view-001", config)
    assert image.shape == (72, 96, 3)
    assert frame["pattern"] == common.board_pattern(config)
    if head:
        common.check_frame_sync(frame, config)
        assert frame["head_q2"] == [0., 0.]
        assert frame["sensor_sync"]["color_timestamp_ns"] == 20_000_000
        assert frame["sensor_sync"]["joint_timestamp_ns"] == 19_000_000
        assert frame["sensor_sync"]["color_timestamp_ms"] == 20.
        assert frame["sensor_sync"]["joint_timestamp_ms"] == 19.
    else:
        assert wrist.check_frame(config, frame) == [0.] * 14
    run(config, session, 2, True)
    assert [p.name for p in common.enumerate_views(session)] == ["view-001", "view-002"]
    if not head:
        frame["camera_frame_id"] = "wrong"
        common.write_json(session / "view-002" / "frame.json", frame)
        with pytest.raises(ValueError, match="frame ID"):
            run(config, session, 1, True)
    config["board"]["square_m"] *= 2
    with pytest.raises(ValueError, match="board arguments"):
        run(config, session, 1, True)


def test_append_undo_and_failed_writes_leave_previous_views_untouched(tmp_path, monkeypatch):
    config = common.load_config(CONFIGS / "head_config.example.json")
    image = np.zeros((10, 10, 3), np.uint8)
    frame = {"pattern": config["board"], "head_q2": [0., 0.]}
    with capture.CaptureSession(config, tmp_path, append=True) as storage:
        original = storage.save(image, frame, image)
    with capture.CaptureSession(config, tmp_path, append=True) as storage:
        assert storage.undo() is None
        with pytest.raises(ValueError, match="image size"):
            storage.save(image[:5], frame, image)
        second = storage.save(image, frame, image)
        assert storage.undo().name == second.name
        assert not second.exists()
        monkeypatch.setattr(cv2, "imwrite", lambda *_: False)
        with pytest.raises(OSError, match="Cannot write"):
            storage.save(image, frame, image)
    assert common.enumerate_views(tmp_path) == [original]


def test_profile_skew_limit_is_respected(tmp_path):
    config = common.load_config(CONFIGS / "head_config.example.json")
    profile = tmp_path / "profile.json"
    common.write_json(profile, {"camera": {"max_state_skew_ms": 12}})
    config["capture"]["profile"] = str(profile)
    args = common.build_parser().parse_args(["capture", "--auto"])
    assert head_ros.settings(config, args)["max_skew_ms"] == 12
    config["capture"]["max_state_skew_ms"] = 8
    assert head_ros.settings(config, args)["max_skew_ms"] == 8


@pytest.mark.parametrize("override", [None, {"source": "cli"}])
def test_preview_intrinsics_config_and_override(tmp_path, monkeypatch, override):
    config = common.load_config(CONFIGS / "head_config.example.json")
    config["_path"] = tmp_path / "config.json"
    config["capture"]["preview_intrinsics"] = "preview.json"
    common.write_json(tmp_path / "preview.json", {"source": "config"})

    class StopBeforePreview(Exception):
        pass

    def check_preview(cfg, paths, nominal_pose, intrinsics):
        assert intrinsics == (override or {"source": "config"})
        raise StopBeforePreview

    monkeypatch.setattr(capture, "_load_history", check_preview)
    with pytest.raises(StopBeforePreview):
        capture.run_capture(config, tmp_path / "session", 1, False, True, None, None, None,
                            intrinsics=override)


def test_partial_install_restores_previous_views(tmp_path, monkeypatch):
    config = {"capture": {"replace_on_complete": True}}
    session = tmp_path / "session"
    old = session / "view-001"
    old.mkdir(parents=True)
    (old / "color.png").write_bytes(b"previous")
    image = np.zeros((10, 10, 3), np.uint8)
    rename = Path.rename

    def fail_second(path, target):
        if target == session / "view-002":
            raise OSError("install failed")
        return rename(path, target)

    with pytest.raises(OSError, match="install failed"):
        with capture._capture_storage(config, session, 2, False, True) as storage:
            storage.save(image, {}, image)
            storage.save(image, {}, image)
            monkeypatch.setattr(Path, "rename", fail_second)
    assert (old / "color.png").read_bytes() == b"previous"
    assert common.enumerate_views(session) == [old]


def test_append_rejects_corrupt_image_even_with_size_metadata(tmp_path):
    config = common.load_config(CONFIGS / "head_config.example.json")
    view = tmp_path / "view-001"
    view.mkdir()
    (view / "color.png").write_bytes(b"truncated")
    common.write_json(view / "frame.json", {"pattern": config["board"], "head_q2": [0., 0.],
                                            "width": 10, "height": 10})
    with pytest.raises(ValueError, match="Cannot read"):
        with capture.CaptureSession(config, tmp_path, append=True):
            pytest.fail("Corrupt session accepted")
