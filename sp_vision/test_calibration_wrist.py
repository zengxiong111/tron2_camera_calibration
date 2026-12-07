from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import calibration_wrist as wrist


def _config(side="right"):
    name = "wrist_config.example.json" if side == "right" else "wrist_left_config.example.json"
    return wrist.load_config(Path(__file__).parent / "configs" / name)


@pytest.mark.parametrize("side,letter", [("right", "R"), ("left", "L")])
def test_camera_is_fixed_to_roll_link_but_moves_relative_to_pitch_link(side, letter):
    config = _config(side)
    model = wrist.common.UrdfKinematics(wrist.common.config_path(config, config["robot"]["urdf"]))
    nominal = wrist.nominal_matrix(config, model)
    assert wrist.check_model_consistency(config, model)["passed"]
    zero = model.matrix(f"wrist_pitch_{letter}_Link", f"wrist_roll_{letter}_Link", {f"wrist_roll_{letter}_Joint": 0}) @ nominal
    rolled = model.matrix(f"wrist_pitch_{letter}_Link", f"wrist_roll_{letter}_Link", {f"wrist_roll_{letter}_Joint": .4}) @ nominal
    assert not np.allclose(zero[:3, :3], rolled[:3, :3])
    assert np.allclose(nominal, model.matrix(f"wrist_roll_{letter}_Link", config["robot"]["camera_frame"], {}))


@pytest.mark.parametrize("side", ["right", "left"])
def test_capture_state_requires_named_joint_values_and_synchronized_stamps(side):
    config = _config(side)
    source = config["robot"]["ros2_joint_names"]["left"] + config["robot"]["ros2_joint_names"]["right"]
    joints = dict(zip(source, np.linspace(-.3, .3, 14)))
    frame = {"camera_frame_id": f"{side}_color_optical_frame", "arm_q14": wrist.arm_state(config, joints),
             "sensor_sync": {"image_stamp_ns": 1_000_000_000, "joint_stamp_ns": 1_050_000_000,
                             "joints": joints}}
    assert np.allclose(wrist.check_frame(config, frame), frame["arm_q14"])
    frame["camera_frame_id"] = "left_color_optical_frame" if side == "right" else "right_color_optical_frame"
    with pytest.raises(ValueError, match="camera frame ID"):
        wrist.check_frame(config, frame)
    frame["camera_frame_id"] = f"{side}_color_optical_frame"
    frame["sensor_sync"]["joint_stamp_ns"] = 1_200_000_000
    with pytest.raises(ValueError, match="synchronization"):
        wrist.check_frame(config, frame)
    frame["sensor_sync"]["joint_stamp_ns"] = 1_050_000_000
    del joints[source[7]]
    with pytest.raises(ValueError, match="lacks"):
        wrist.check_frame(config, frame)


@pytest.mark.parametrize("side", ["right", "left"])
def test_probe_compares_ros2_order_with_head_validation_controller_state(tmp_path, monkeypatch, side):
    config = _config(side)
    names = config["robot"]["ros2_joint_names"]["left"] + config["robot"]["ros2_joint_names"]["right"]
    values = np.linspace(-.7, .7, 14)
    sample = {"frame_id": f"{side}_color_optical_frame", "image_stamp_ns": 1_000_000_000,
              "joint_stamp_ns": 1_002_000_000, "joints": dict(zip(names, values))}
    monkeypatch.setattr(wrist, "capture_pair", lambda _: (np.zeros((4, 5, 3), dtype=np.uint8), sample))
    monkeypatch.setattr(wrist, "vendor_arm_state", lambda _: (values + .0001).tolist())
    output = tmp_path / "probe.json"
    wrist.probe_command(config, output)
    report = wrist.common.read_json(output)
    assert report["side"] == side
    assert report["mapping_check"]["passed"]
    assert report["mapping_check"]["max_ros2_vendor_difference_rad"] < .005
    assert report["state_skew_ms"] == 2


def test_touch_validation_rejects_tcp_from_other_arm(tmp_path):
    config = _config()
    selection = tmp_path / "selection.json"
    pivot = tmp_path / "pivot.json"
    wrist.common.write_json(selection, {"kind": "sp_vision_wrist_touch_selection",
                                        "corners": [{}, {}, {}]})
    wrist.common.write_json(pivot, {"kind": "sp_vision_tcp_pivot", "side": "right",
                                    "passed": True, "tip_in_wrist_m": [0, 0, 0]})
    with pytest.raises(ValueError, match="selected touch arm"):
        wrist.validate_command(config, selection, "left", [tmp_path] * 3, pivot,
                               tmp_path / "report.json")


@pytest.mark.parametrize("side", ["right", "left"])
def test_capture_replaces_previous_view_only_after_complete_save(tmp_path, monkeypatch, side):
    config = _config(side)
    session = tmp_path / "validation"
    previous = session / "view-001"
    previous.mkdir(parents=True)
    (previous / "color.png").write_bytes(b"previous")
    (session / "selection.json").write_text("previous selection")
    names = config["robot"]["ros2_joint_names"]["left"] + config["robot"]["ros2_joint_names"]["right"]
    sample = {"frame_id": f"{side}_color_optical_frame", "image_stamp_ns": 1,
              "joint_stamp_ns": 1, "joints": dict.fromkeys(names, 0.0)}
    monkeypatch.setattr(wrist, "capture_pair", lambda _config: (np.zeros((4, 5, 3), dtype=np.uint8), sample))
    monkeypatch.setattr(wrist.common, "detect_board", lambda *_args: (
        np.zeros((70, 2), dtype=np.float32), {"accepted": True}))
    monkeypatch.setattr(wrist.common, "draw_detection", lambda image, *_args: image)
    monkeypatch.setattr(wrist.cv2, "imshow", lambda *_args: None)
    monkeypatch.setattr(wrist.cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(wrist.cv2, "imwrite", lambda path, _image: Path(path).write_bytes(b"new") or True)

    monkeypatch.setattr(wrist.cv2, "waitKey", lambda _delay: ord("q"))
    wrist.capture_command(config, session, 1, False)
    assert (previous / "color.png").read_bytes() == b"previous"

    monkeypatch.setattr(wrist.cv2, "waitKey", lambda _delay: ord("s"))
    wrist.capture_command(config, session, 1, False)
    assert (previous / "color.png").read_bytes() == b"new"
    assert wrist.common.read_json(previous / "frame.json")["camera_id"] == f"{side}_wrist_color"
    assert (session / "selection.json").read_text() == "previous selection"


@pytest.mark.parametrize("field,value", [
    ("side", "right"), ("mount_link", "wrist_roll_R_Link"),
    ("camera_frame", "right_wrist_camera_color_optical_frame"),
])
def test_left_config_rejects_mixed_camera_and_mount(tmp_path, field, value):
    config = _config("left")
    config.pop("_path")
    config["robot"][field] = value
    path = tmp_path / "mixed.json"
    wrist.common.write_json(path, config)
    with pytest.raises(ValueError):
        wrist.load_config(path)


def test_left_config_rejects_right_image_topic(tmp_path):
    config = _config("left")
    config.pop("_path")
    config["capture"]["color_topic"] = "/camera/right/color/image_resized/compressed"
    path = tmp_path / "mixed.json"
    wrist.common.write_json(path, config)
    with pytest.raises(ValueError, match="left resized color topic"):
        wrist.load_config(path)


def test_left_camera_fk_uses_left_arm_only():
    config = _config("left")
    model = wrist.common.UrdfKinematics(wrist.common.config_path(config, config["robot"]["urdf"]))
    neutral = wrist.mount_matrix(config, model, [0.0] * 14)
    right_moved = [0.0] * 7 + [.2] * 7
    left_moved = [.2] * 7 + [0.0] * 7
    assert np.allclose(neutral, wrist.mount_matrix(config, model, right_moved))
    assert not np.allclose(neutral, wrist.mount_matrix(config, model, left_moved))


def test_left_pivot_defaults_to_left_arm_and_separate_directory(monkeypatch):
    calls = []
    monkeypatch.setattr(wrist.common, "pivot_command", lambda *args: calls.append(args) or True)
    path = Path(__file__).parent / "configs" / "wrist_left_config.example.json"
    assert wrist.main(["--config", str(path), "pivot", "--states", "a", "b", "c", "d"]) == 0
    assert calls[0][1] == "left"
    assert calls[0][3] == wrist.DEFAULT_SESSION.with_name("left_wrist_camera_session") / "tcp/wrist_tcp_pivot.json"


def test_custom_session_keeps_intrinsics_and_extrinsics_together(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(wrist, "extrinsics_command", lambda *args: calls.append(args) or True)
    path = Path(__file__).parent / "configs" / "wrist_left_config.example.json"
    session = tmp_path / "new-left-session"
    assert wrist.main(["--config", str(path), "extrinsics", "--session", str(session)]) == 0
    assert calls[0][1:] == (session, session / "wrist_intrinsics.json", session / "wrist_extrinsics.json")


@pytest.mark.parametrize("side", ["right", "left"])
def test_extrinsics_recovers_mount_from_selected_arm_fk(tmp_path, monkeypatch, side):
    config = _config(side)
    model = wrist.common.UrdfKinematics(wrist.common.config_path(config, config["robot"]["urdf"]))
    expected_mount = wrist.nominal_matrix(config, model).copy()
    expected_mount[:3, 3] += [.008, -.005, .003]
    board = np.eye(4)
    board[:3, :3] = wrist.Rotation.from_rotvec([.2, -.1, .3]).as_matrix()
    board[:3, 3] = [.7, .1, .4]
    rng = np.random.default_rng(13)
    records = {}
    for index in range(24):
        arm = rng.uniform(-.5, .5, 14)
        mount_to_base = wrist.mount_matrix(config, model, arm)
        name = f"view-{index + 1:03d}"
        records[name] = {"name": name, "A": mount_to_base,
                         "Y": wrist.common.invert(expected_mount) @ wrist.common.invert(mount_to_base) @ board,
                         "pnp_rms_px": 0.0, "arm_q14": arm}
    monkeypatch.setattr(wrist, "pose_records", lambda _config, _session, names, _intrinsics, _model:
                        ([records[name] for name in names], []))
    intrinsics = tmp_path / "intrinsics.json"
    names = list(records)
    wrist.common.write_json(intrinsics, {"passed": True, "pattern": config["board"],
                                        "camera_frame": config["robot"]["camera_frame"],
                                        "color_topic": config["capture"]["color_topic"],
                                        "training_views": names[:-6], "holdout_views": names[-6:]})
    output = tmp_path / "extrinsics.json"
    assert wrist.extrinsics_command(config, tmp_path, intrinsics, output)
    result = wrist.common.read_json(output)
    assert result["kind"] == f"sp_vision_{side}_wrist_extrinsics"
    assert result["mount_link"] == config["robot"]["mount_link"]
    assert np.allclose(result["T_wrist_roll_camera"], expected_mount, atol=1e-7)
    assert len(result["holdout"]) == 6


def test_left_selection_rejects_right_extrinsics(tmp_path):
    config = _config("left")
    intrinsics, extrinsics = tmp_path / "intrinsics.json", tmp_path / "extrinsics.json"
    wrist.common.write_json(intrinsics, {"passed": True, "camera_frame": config["robot"]["camera_frame"],
                                        "color_topic": config["capture"]["color_topic"]})
    wrist.common.write_json(extrinsics, {"passed": True, "kind": "sp_vision_right_wrist_extrinsics",
                                        "mount_link": "wrist_roll_R_Link",
                                        "camera_frame": "right_wrist_camera_color_optical_frame"})
    with pytest.raises(ValueError, match="does not belong to this wrist camera"):
        wrist.select_validation_command(config, tmp_path, intrinsics, extrinsics,
                                        tmp_path / "selection.json", None, None)
