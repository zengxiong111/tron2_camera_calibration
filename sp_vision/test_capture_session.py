from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from sp_vision import calibration as common
from sp_vision import capture_session as capture


@pytest.fixture
def board():
    return {"board": {"columns": 7, "rows": 10, "square_m": .015}}


def test_replacement_keeps_old_session_until_save_and_undo_preserves_files(tmp_path, board):
    session = tmp_path / "head"
    existing = session / "view-001"
    existing.mkdir(parents=True)
    (existing / "color.png").write_bytes(b"old.png")
    (session / "head_extrinsics.json").write_text("old calibration")
    image = np.zeros((20, 20, 3), np.uint8)
    frame = {"pattern": common.board_pattern(board)}
    with capture.CaptureSession(board, session):
        assert (existing / "color.png").read_bytes() == b"old.png"
    assert not list(tmp_path.glob("head.backup-*"))

    with capture.CaptureSession(board, session) as storage:
        assert storage.save(image, frame, image) == existing
        backup, = tmp_path.glob("head.backup-*")
        assert (backup / "view-001" / "color.png").read_bytes() == b"old.png"
        assert (backup / "head_extrinsics.json").read_text() == "old calibration"
        assert common.read_json(existing / "frame.json") == frame
        retained = storage.undo()
        assert not existing.exists()
        assert common.read_json(retained / "frame.json") == frame
        assert storage.save(image, frame, image) == existing

    with capture.CaptureSession(board, session, append=True) as storage:
        assert storage.undo() is None
        assert storage.existing == [existing]
        assert storage.save(image, frame, image).name == "view-002"
        assert storage.undo().is_dir()
    assert existing.is_dir()


def test_incomplete_first_save_leaves_original_active(tmp_path, board, monkeypatch):
    session = tmp_path / "head"
    session.mkdir()
    (session / "old.txt").write_text("keep")
    image = np.zeros((10, 10, 3), np.uint8)
    imwrite = cv2.imwrite

    def fail_marked(path, pixels):
        return Path(path).name != "corners.png" and imwrite(path, pixels)

    with capture.CaptureSession(board, session) as storage:
        monkeypatch.setattr(cv2, "imwrite", fail_marked)
        with pytest.raises(OSError, match="corners.png"):
            storage.save(image, {}, image)
        assert storage.saved == []
        assert (session / "old.txt").read_text() == "keep"
        assert list(tmp_path.glob("head.backup-*")) == []
    assert not list(session.glob("view-*"))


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

    def latest():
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
    assert capture.run_capture(board, session, 1, False, True, SimpleNamespace(latest=latest), None, None) == 1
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
