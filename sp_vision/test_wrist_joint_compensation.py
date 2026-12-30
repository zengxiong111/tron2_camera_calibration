from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from sp_vision import calibration_wrist as wrist
from sp_vision import wrist_in_head_overlay as overlay


CONFIGS = Path(__file__).parent / "configs"


def make_records(config, model, offset, *, vary_upstream=True):
    mount = wrist.nominal_matrix(config, model).copy()
    mount[:3, 3] += [.008, -.005, .003]
    board = wrist.common.transform(Rotation.from_rotvec([.2, -.1, .3]).as_matrix(), [.7, .1, .4])
    joint, index = wrist.proximal_roll_joint(config)
    rng = np.random.default_rng(13)
    records = {}
    for number in range(24):
        arm = rng.uniform(-.5, .5, 14)
        if not vary_upstream:
            arm[index - 1] = 0
        corrected = wrist.compensated_arm(arm, (joint, index, offset))
        corrected_mount = wrist.mount_matrix(config, model, corrected)
        name = f"view-{number + 1:03d}"
        records[name] = {
            "name": name, "A": wrist.mount_matrix(config, model, arm), "arm_q14": arm,
            "Y": wrist.common.invert(mount) @ wrist.common.invert(corrected_mount) @ board,
            "pnp_rms_px": 0.0,
        }
    return records, mount


def solve_fixture(tmp_path, config, monkeypatch, records):
    names = list(records)
    intrinsics = tmp_path / "intrinsics.json"
    output = tmp_path / "extrinsics.json"
    wrist.common.write_json(intrinsics, {
        "passed": True, "pattern": config["board"],
        "camera_frame": config["robot"]["camera_frame"], "color_topic": config["capture"]["color_topic"],
        "training_views": names[:-6], "holdout_views": names[-6:],
    })

    def run(*, missing_name=None):
        monkeypatch.setattr(wrist, "pose_records", lambda _c, _s, names, _i, _m: (
            [records[name] for name in names if name != missing_name],
            [{"view": missing_name, "reason": "missing pose"}] if missing_name in names else [],
        ))
        passed = wrist.extrinsics_command(config, tmp_path, intrinsics, output, fit_joint_offset="proximal_roll")
        return passed, wrist.common.read_json(output)

    return run


def test_joint_fit_recovers_offset_and_freezes_it_for_all_holdouts(tmp_path, monkeypatch):
    config = wrist.load_config(CONFIGS / "wrist_left_config.example.json")
    model = wrist.common.robot_kinematics(config)
    records, expected_mount = make_records(config, model, .073)
    run = solve_fixture(tmp_path, config, monkeypatch, records)
    passed, clean = run()
    assert passed and clean["holdout_complete"]
    assert clean["joint_compensation"]["offset_rad"] == pytest.approx(.073, abs=1e-6)
    assert np.allclose(clean["T_wrist_roll_camera"], expected_mount, atol=1e-6)
    last = next(reversed(records))
    records[last]["Y"][0, 3] += .1
    passed, altered = run()
    assert not passed and altered["holdout_complete"]
    assert altered["joint_compensation"] == clean["joint_compensation"]
    assert altered["T_wrist_roll_camera"] == clean["T_wrist_roll_camera"]
    passed, missing = run(missing_name=last)
    assert not passed and not missing["holdout_complete"]
    assert missing["joint_compensation"] == clean["joint_compensation"]


def test_joint_fit_rejects_offset_absorbed_by_board_transform(tmp_path, monkeypatch):
    config = wrist.load_config(CONFIGS / "wrist_config.example.json")
    model = wrist.common.robot_kinematics(config)
    records, _ = make_records(config, model, -.073, vary_upstream=False)
    passed, result = solve_fixture(tmp_path, config, monkeypatch, records)()
    assert not passed and result["holdout_complete"]
    assert not result["solver"]["joint_offset_fit"]["observable"]


def test_visual_kinematics_applies_compensation_once_without_changing_input(tmp_path):
    config_path = CONFIGS / "wrist_config.example.json"
    config = wrist.load_config(config_path)
    model = wrist.common.robot_kinematics(config)
    head_config = wrist.common.load_config(CONFIGS / "head_config.example.json")
    joint, index = wrist.proximal_roll_joint(config)
    image_geometry = {"passed": True, "image_size": [640, 480], "camera_matrix":
                      [[420, 0, 320], [0, 420, 240], [0, 0, 1]], "distortion": [0.] * 5}
    head_extrinsics = {
        "passed": True, "kind": "sp_vision_pitch_camera_extrinsics",
        "pitch_link": head_config["robot"]["pitch_link"], "head_joint_names": head_config["robot"]["head_joint_names"],
        "T_pitch_camera": wrist.common.nominal_camera_matrix(head_config, model),
    }
    wrist_extrinsics = {
        "passed": True, "kind": "sp_vision_right_wrist_extrinsics",
        "mount_link": config["robot"]["mount_link"], "camera_frame": config["robot"]["camera_frame"],
        "T_wrist_roll_camera": wrist.nominal_matrix(config, model),
        "joint_compensation": {"joint_name": joint, "arm_q14_index": index, "offset_rad": -.075},
    }
    files = {"head": {}, "wrist": {}}
    for camera, kind, document in (
        ("head", "intrinsics", image_geometry), ("head", "extrinsics", head_extrinsics),
        ("wrist", "intrinsics", {**image_geometry, "camera_frame": config["robot"]["camera_frame"],
                                "color_topic": config["capture"]["color_topic"]}),
        ("wrist", "extrinsics", wrist_extrinsics),
    ):
        files[camera][kind] = tmp_path / f"{camera}-{kind}.json"
        wrist.common.write_json(files[camera][kind], document)
    calibration = overlay.Calibration(None, config_path, files=files)
    names = config["robot"]["ros2_joint_names"]
    measured = dict.fromkeys(names["left"] + names["right"] + calibration.head_names, 0.)
    pose, head = calibration.camera_poses(measured)
    expected_arm = wrist.compensated_arm([0.] * 14, (joint, index, -.075))
    assert np.allclose(pose, wrist.mount_matrix(config, model, expected_arm) @ calibration.wrist_mount)
    assert np.allclose(head, wrist.common.head_matrix(head_config, model, [0., 0.]) @ calibration.head_mount)
    assert all(value == 0 for value in measured.values())
    with pytest.raises(ValueError, match="joint order"):
        wrist.parse_joint_compensation(config, {**wrist_extrinsics["joint_compensation"], "arm_q14_index": index - 7})
