from types import SimpleNamespace

import numpy as np
import pytest

from sp_vision import calibration as common
from sp_vision import calibration_bundle as bundle
from sp_vision import calibration_wrist as wrist
from sp_vision import preview_wrist_in_head as preview


@pytest.fixture
def sessions(tmp_path):
    args = SimpleNamespace(head_config=bundle.HEAD_CONFIG, left_config=bundle.LEFT_CONFIG,
                           right_config=bundle.WRIST_CONFIG, robot_accid="test-rig",
                           output_dir=tmp_path / "bundle")
    for camera in ("head", "left", "right"):
        session = tmp_path / camera
        setattr(args, f"{camera}_session", session)
        config = common.load_config(getattr(args, f"{camera}_config"))
        model = common.robot_kinematics(config)
        robot = config["robot"]
        intr = {"passed": True, "image_size": [640, 480], "rms_px": .2,
                "camera_matrix": [[430, 0, 320], [0, 430, 240], [0, 0, 1]],
                "distortion": [0.] * 5}
        if camera == "head":
            prefix = "head"
            ext = {"passed": True, "kind": "sp_vision_pitch_camera_extrinsics",
                   "pitch_link": robot["pitch_link"], "head_joint_names": robot["head_joint_names"],
                   "T_pitch_camera": common.nominal_camera_matrix(config, model)}
        else:
            prefix = "wrist"
            intr.update(camera_frame=robot["camera_frame"], color_topic=config["capture"]["color_topic"])
            name, index = wrist.proximal_roll_joint(config)
            ext = {"passed": True, "kind": f"sp_vision_{camera}_wrist_extrinsics",
                   "mount_link": robot["mount_link"], "camera_frame": robot["camera_frame"],
                   "T_wrist_roll_camera": wrist.nominal_matrix(config, model),
                   "joint_compensation": {"joint_name": name, "arm_q14_index": index, "offset_rad": .05}}
        common.write_json(session / f"{prefix}_intrinsics.json", intr)
        common.write_json(session / f"{prefix}_extrinsics.json", ext)
    return args


def test_bundle_preserves_results_and_preview_compares_the_same_mount(sessions):
    manifest = bundle.export_bundle(sessions)
    sides = bundle.load_calibrations(manifest, sessions.head_config, sessions.left_config, sessions.right_config)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    names = sides["left"].head_names + sides["left"].arm_names
    sample = {"joints": dict.fromkeys(names, 0.), "image_stamp_ns": 10, "joint_stamp_ns": 10,
              "state_skew_ms": 0.}
    projections, snapshot = preview.project_wrists(image, sample, sides)
    assert set(projections) == {"left", "right"}
    for side, cal in sides.items():
        rec = snapshot["sides"][side]
        assert rec["comp"]["offset_deg"] == pytest.approx(np.degrees(.05))
        assert np.allclose(rec["comp"]["base_xyz_m"], cal.camera_poses(sample["joints"])[0][:3, 3])
        assert not np.allclose(rec["comp"]["base_xyz_m"], rec["zero_deg"]["base_xyz_m"])
    assert all(q == 0 for q in sample["joints"].values())
    overlay = preview.render_preview(image, projections, snapshot["sides"], 0., False, True, True, True, None, None)
    assert overlay.shape[0] > image.shape[0]
    source = manifest.parent / "left_wrist_extrinsics.json"
    assert source.read_bytes() == (sessions.left_session / "wrist_extrinsics.json").read_bytes()
    source.write_text("{}")
    with pytest.raises(ValueError, match="source hash changed"):
        bundle.load_calibrations(manifest, sessions.head_config, sessions.left_config, sessions.right_config)


def test_rejected_camera_does_not_leave_partial_bundle(sessions):
    common.write_json(sessions.right_session / "wrist_intrinsics.json", {"passed": False})
    with pytest.raises(ValueError, match="has not passed"):
        bundle.export_bundle(sessions)
    assert not sessions.output_dir.exists()
