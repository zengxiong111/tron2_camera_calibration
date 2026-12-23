from concurrent.futures import Future
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from sp_vision import calibration as common
from sp_vision import auto_capture as capture, calibration_wrist as wrist


@pytest.fixture
def board():
    return {"board": {"columns": 7, "rows": 10, "square_m": .015}}


def test_checkerboard_chooses_consistent_base_direction_and_preserves_override(board):
    image = np.zeros((480, 640, 3), np.uint8)
    intrinsics = {"image_size": [640, 480], "camera_matrix": [[420, 0, 320], [0, 420, 240], [0, 0, 1]],
                  "distortion": [0] * 5}
    camera, distortion = capture._camera_geometry(image, intrinsics)
    corners, _ = cv2.projectPoints(common.board_points(board), np.array([.25, .08, .12]),
                                  np.array([-.06, -.06, .5]), camera, distortion)
    corners = corners.reshape(-1, 2)
    frame = {"detection": {"accepted": True}}
    original = capture._Observation(image, frame, corners, np.eye(4), True, 0.0)
    forward = capture._preview(board, original, intrinsics, None)
    reversed_input = capture._Observation(image, frame, corners[::-1].copy(), np.eye(4), True, 0.0)
    automatic = capture._preview(board, reversed_input, intrinsics, forward.board_x)
    assert automatic.metrics["accepted"]
    assert automatic.frame["corner_order_reversed_180"]
    np.testing.assert_array_equal(automatic.corners, corners)
    reference = np.cross(forward.board_x, [0., 0., 1.])
    reference /= np.linalg.norm(reference)
    ambiguous = capture._preview(board, original, intrinsics, reference)
    assert not ambiguous.metrics["accepted"]
    manually_selected = capture._preview(board, original, intrinsics, reference, flip=True)
    assert manually_selected.metrics["accepted"]
    assert manually_selected.frame["corner_order_reversed_180"]


def test_auto_countdown_restarts_on_motion(tmp_path, board, monkeypatch):
    image = np.zeros((480, 640, 3), np.uint8)
    clock = SimpleNamespace(tick=0)
    namespace = SimpleNamespace(monotonic=lambda: clock.tick * .12, time=lambda: clock.tick * .12)
    outcomes = []

    class ImmediateWorker:
        def __init__(self, **_):
            pass

        def submit(self, task, *args):
            future = Future()
            future.set_result(task(*args))
            return future

        def shutdown(self, **_):
            pass

    def step(_):
        clock.tick += 1
        return ord("q") if clock.tick > 30 else 255

    class Stream:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            pass

        def latest(self):
            return image, {"stationary": clock.tick != 3, "tick": clock.tick}

    def observe(_, data, sample, acquired, *_args):
        frame = {"detection": {"accepted": True}, "tick": sample["tick"]}
        corners = np.array([[100, 100], [200, 200]], dtype=np.float32)
        return capture._Observation(data, frame, corners, np.eye(4), sample["stationary"], acquired)

    monkeypatch.setattr(capture, "time", namespace)
    monkeypatch.setattr(capture, "ThreadPoolExecutor", ImmediateWorker)
    monkeypatch.setattr(capture, "_observe", observe)
    monkeypatch.setattr(capture, "_board_x", lambda *_: np.array([1., 0., 0.]))
    preview = np.pad(image, ((0, 24), (0, 40), (0, 0)), constant_values=220)
    monkeypatch.setattr(capture, "_render", lambda *_: preview)
    monkeypatch.setattr(capture, "_beep", lambda: outcomes.append(clock.tick))
    monkeypatch.setattr(cv2, "namedWindow", lambda *_: None)
    monkeypatch.setattr(cv2, "imshow", lambda *_: None)
    monkeypatch.setattr(cv2, "waitKey", step)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: None)
    session = tmp_path / "session"
    assert capture.run_capture(board, session, 1, False, Stream(), None, None) == 1
    saved = common.read_json(session / "view-001" / "frame.json")
    assert saved["tick"] >= 9  # Five distinct good intervals after motion ended.
    assert outcomes == [saved["tick"] + 2]
    for name in ("color.png", "corners.png"):
        pixels = cv2.imread(str(session / "view-001" / name))
        np.testing.assert_array_equal(pixels, image)


def test_diversity_requires_meaningful_change_from_last_pose():
    image = np.zeros((480, 640, 3), np.uint8)
    previous = capture._SavedPose(np.eye(4), np.array([100., 100.]), None, None)
    corners = np.array([[90., 90.], [110., 110.]])
    pose = np.eye(4)
    view = capture._Observation(image, {}, corners, pose, True, 0.)
    assert not capture._is_diverse(view, previous)
    view.corners = corners + [61., 0.]
    assert capture._is_diverse(view, previous)
    view.corners = corners
    view.pose[0, 3] = .041
    assert capture._is_diverse(view, previous)
    view.pose = np.eye(4)
    view.pose[:3, :3] = cv2.Rodrigues(np.deg2rad([0., 0., 8.1]))[0]
    assert capture._is_diverse(view, previous)


def test_preview_shows_configured_excitation_skew_and_holdout(monkeypatch, board):
    board["quality"] = {"min_mount_rotation_span_deg": 25, "min_secondary_rotation_rad": .15}
    image = np.zeros((480, 640, 3), np.uint8)
    frame = {"detection": {"accepted": True}, "sensor_sync": {"state_skew_ms": 0},
             "corner_order_source": "automatic", "corner_order_reversed_180": True}
    corners = np.array([[100., 100.], [125., 105.], [100., 140.]])
    observation = capture._Observation(image, frame, corners, np.eye(4), True, 0.)
    history = [capture._SavedPose(np.eye(4), np.array([200., 200.]), None, None)]
    labels = []
    monkeypatch.setattr(common, "draw_detection", lambda *_, **__: image.copy())
    monkeypatch.setattr(cv2, "putText", lambda _, label, *_args: labels.append(label))
    capture._render(board, observation, history, 1, 1, 2, 1, "Board ready")
    assert any("Skew 0.0 ms" in label and "Coverage 1/9" in label for label in labels)
    assert any("0.0/25 deg" in label and "0.000/0.15 rad" in label for label in labels)
    assert any("AUTO-FLIPPED CORNER ORDER" in label for label in labels)
    assert any("Holdout views now" in label for label in labels)


@pytest.mark.parametrize("width, height", [(640, 480), (320, 240)])
def test_preview_keeps_the_full_camera_frame_in_sensor_orientation(board, width, height):
    image = np.empty((height, width, 3), np.uint8)
    image[:, :width // 2] = (0, 50, 240)
    image[:, width // 2:] = (200, 100, 0)
    image[-1, :] = (40, 210, 90)
    frame = {"detection": {"accepted": False}}
    view = capture._Observation(image, frame, None, None, False, 0.0)

    preview = capture._render(board, view, [], 0, 0, 40, 6, "Board outside quality limits")

    assert preview.shape[0] > height
    assert preview[height:].any()
    np.testing.assert_array_equal(preview[:height, :width], image)


CONFIGS = Path(__file__).parent / "configs"


@pytest.mark.parametrize("camera, module, filename", [
    ("head", common, "head_config.example.json"),
    ("wrist", wrist, "wrist_left_config.example.json"),
    ("wrist", wrist, "wrist_config.example.json"),
])
def test_only_explicit_auto_uses_the_stream(camera, module, filename, tmp_path, monkeypatch):
    calls = []
    args = ["--config", str(CONFIGS / filename), "capture", "--session", str(tmp_path),
            "--append", "--count", "3"]
    monkeypatch.setattr(module, "capture_command", lambda cfg, session, count, append:
                        calls.append(("manual", session, count, append)))
    monkeypatch.setattr(capture, f"capture_{camera}", lambda cfg, session, count, append:
                        calls.append(("auto", session, count, append)))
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

    def save_one(config, count, stream, build_frame, nominal_pose, storage, history, intrinsics):
        names = config["robot"].get("ros2_joint_names")
        joints = config["robot"]["head_joint_names"] if head else names["left"] + names["right"]
        moving = joints if head else names[side]
        assert requested["joint_names"] == moving
        assert requested["host"] == "test-camera-host"
        assert requested["topic"] == ("/camera/top/color/image_raw/compressed" if head
                                       else f"/camera/{side}/color/image_resized/compressed")
        sample = {"frame_id": "top_color_optical_frame" if head else f"{side}_color_optical_frame",
                  "joints": dict.fromkeys(joints, 0.), "stationary": True,
                  "image_stamp_ns": 20_000_000, "joint_stamp_ns": 19_000_000}
        image = np.zeros((72, 96, 3), np.uint8)
        wrapped = capture._observe(config, image, sample, 0., build_frame, nominal_pose)
        assert wrapped.pose.shape == (4, 4)
        assert wrapped.metrics["accepted"]
        storage.save(image, wrapped.frame, image)

    monkeypatch.setattr(capture, "SshCaptureStream", stream)
    monkeypatch.setattr(capture, "_capture_loop", save_one)
    monkeypatch.setattr(common, "detect_board", lambda *_: (np.zeros((70, 2)), {"accepted": True}))
    run = capture.capture_head if head else capture.capture_wrist
    run(config, session, 2, False)
    assert (old / "color.png").read_bytes() == b"previous"
    assert not (session / "view-001").exists()
    run(config, session, 1, False)
    assert not old.exists()
    assert (session / "probe.json").read_text() == "keep"
    image, frame, _, _ = common.load_view(session / "view-001", config)
    assert image.shape == (72, 96, 3)
    assert frame["pattern"] == config["board"]
    if head:
        common.check_frame_sync(frame, config)
        assert frame["head_q2"] == [0., 0.]
        # The existing visual board-check reader requires head timestamps in milliseconds.
        assert frame["sensor_sync"]["color_timestamp_ms"] == 20.
        assert frame["sensor_sync"]["joint_timestamp_ms"] == 19.
    else:
        assert wrist.check_frame(config, frame) == [0.] * 14
    monkeypatch.setattr(capture, "_load_history", lambda *_: [])
    run(config, session, 2, True)
    assert [p.name for p in common.enumerate_views(session)] == ["view-001", "view-002"]
    config["board"]["square_m"] *= 2
    with pytest.raises(ValueError, match="checkerboard arguments"):
        run(config, session, 1, True)


def test_append_undo_and_failed_writes_leave_previous_views_untouched(tmp_path, monkeypatch):
    config = common.load_config(CONFIGS / "head_config.example.json")
    image = np.zeros((10, 10, 3), np.uint8)
    frame = {"pattern": config["board"], "head_q2": [0., 0.]}
    with capture._views(config, tmp_path, True) as storage:
        original = storage.save(image, frame, image)
    with capture._views(config, tmp_path, True) as storage:
        assert storage.undo() is None
        with pytest.raises(ValueError, match="image size"):
            storage.save(image[:5], frame, image)
        second = storage.save(image, frame, image)
        assert storage.undo() == second
        assert not second.exists()
        monkeypatch.setattr(cv2, "imwrite", lambda *_: False)
        with pytest.raises(OSError, match="cannot write"):
            storage.save(image, frame, image)
    assert common.enumerate_views(tmp_path) == [original]
