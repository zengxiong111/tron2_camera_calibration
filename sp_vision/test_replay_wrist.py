from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from sp_vision import replay_wrist as replay


def test_checker_order_is_independent_of_detector_reversal(monkeypatch):
    cfg = {"board": {"rows": 4, "columns": 3}}
    y, x = np.indices((4, 3))
    grid = np.stack((x*10+10, y*10+10), axis=-1).reshape(-1, 2).astype("float32")
    image = np.zeros((60, 60, 3), dtype=np.uint8)
    for row, col in np.ndindex(3, 2):
        image[15+10*row, 15+10*col] = 255*((row+col) % 2)
    for raw in (grid, grid[::-1]):
        monkeypatch.setattr(replay.common, "detect_board", lambda *_args: (raw, {"accepted": True}))
        corners, quality, _ = replay.ordered_corners(image, cfg)
        assert quality["accepted"] and np.array_equal(corners, grid)


def test_marker_order_is_preserved_for_partial_view(monkeypatch):
    cfg = {"board": replay.common.marker_board.lab_board(50.0, 10.0)}
    corners = np.arange(24, dtype=np.float32).reshape(-1, 2)
    metrics = {"accepted": True, "marker_ids": [36, 39, 44]}
    monkeypatch.setattr(replay.common, "detect_board", lambda *_: (corners, metrics))

    ordered, quality, flipped = replay.ordered_corners(None, cfg)

    assert np.array_equal(ordered, corners)
    assert quality == metrics
    assert flipped is False


def test_resume_requires_matching_plan_and_separate_output(tmp_path):
    cfg = tmp_path / "config.json"
    cfg.write_text("{}")
    args = SimpleNamespace(config=cfg, source=tmp_path/"source", output=tmp_path/"new",
                           resume=False, tolerance_deg=1)
    stops = [("view-001", np.zeros(7), [])]
    with replay.output_session(args, {}, stops) as (_, remaining):
        assert remaining == stops
    with pytest.raises(ValueError, match="existing"):
        with replay.output_session(args, {}, stops):
            pass
    args.resume = True
    with replay.output_session(args, {}, stops) as (_, remaining):
        assert remaining == stops
    with pytest.raises(ValueError, match="identical"):
        with replay.output_session(args, {}, [("view-001", np.ones(7), [])]):
            pass
    args.output = args.source
    with pytest.raises(ValueError, match="separate"):
        with replay.output_session(args, {}, stops):
            pass


def test_rejected_photo_cannot_create_a_saved_view(tmp_path, monkeypatch):
    cfg = replay.wrist.load_config(Path(__file__).parent / "configs/wrist_left_config.example.json")
    names = cfg["robot"]["ros2_joint_names"]
    sample = {"frame_id":"left_color_optical_frame","image_stamp_ns":20,"joint_stamp_ns":20,
              "joints":dict.fromkeys(names["left"] + names["right"], 0)}
    def acquire(_cfg, *, stationary):
        assert stationary
        return np.zeros((10,10,3),dtype="uint8"), sample
    monkeypatch.setattr(replay.wrist, "capture_pair", acquire)
    monkeypatch.setattr(replay, "ordered_corners", lambda *_: (None, {"accepted":False}, False))
    clock = iter([0., .1, 2.])
    monkeypatch.setattr(replay.time, "monotonic", lambda: next(clock))
    with pytest.raises(RuntimeError, match="not captured"):
        replay.capture_stop(cfg,tmp_path,("view-001",np.zeros(7),[]),1.,1.)
    assert list(tmp_path.iterdir()) == []
