import hashlib
from pathlib import Path

import numpy as np
import pytest

from sp_vision import calibration as head


CONFIG = Path(__file__).parent / 'configs' / 'head_config.example.json'


def fixture(tmp_path, monkeypatch, *, single_yaw_outlier=False, optimizer_success=True):
    config = head.load_config(CONFIG)
    model = head.robot_kinematics(config)
    camera_mount = head.nominal_camera_matrix(config, model)
    board = head.transform(translation=[.4, .3, .5])
    records = {}
    for index in range(20):
        pitch = .4 + .035 * index
        yaw = .25 if single_yaw_outlier and index == 12 else (.0 if single_yaw_outlier else .05 * (index % 7))
        A = head.head_matrix(config, model, [pitch, yaw])
        Y = head.invert(camera_mount) @ head.invert(A) @ board
        if single_yaw_outlier and index == 12:
            Y[0, 3] += .1
        name = f'view-{index + 1:03d}'
        records[name] = {'name': name, 'pitch_to_base': A, 'target_to_camera': Y,
                         'pnp_rms_px': 0., 'head_q2': [pitch, yaw]}
    monkeypatch.setattr(head, 'solve_handeye', lambda *_: (camera_mount, board, {'optimizer_success': optimizer_success}))
    names = list(records)
    intr_path = tmp_path / 'intrinsics.json'
    out_path = tmp_path / 'extrinsics.json'
    head.write_json(intr_path, {'passed': True, 'pattern': head.board_pattern(config),
                                'training_views': names[:-6], 'holdout_views': names[-6:]})

    def run(*, missing_view=None):
        monkeypatch.setattr(head, '_pose_records', lambda _c, _s, names, _i, _k: (
            [records[name] for name in names if name != missing_view],
            [{'view': missing_view, 'reason': 'missing board view'}] if missing_view in names else [],
        ))
        return head.extrinsics_command(config, tmp_path, intr_path, out_path), head.read_json(out_path)

    return run, intr_path


def test_head_acceptance_requires_every_blind_view(tmp_path, monkeypatch):
    run, intrinsics = fixture(tmp_path, monkeypatch)
    passed, result = run()
    assert passed and result['holdout_complete']
    assert result['intrinsics_sha256'] == hashlib.sha256(intrinsics.read_bytes()).hexdigest()
    passed, result = run(missing_view='view-020')
    assert not passed and not result['holdout_complete']


def test_head_rechecks_excitation_of_inliers(tmp_path, monkeypatch):
    run, _ = fixture(tmp_path, monkeypatch, single_yaw_outlier=True)
    with pytest.raises(ValueError, match='insufficient head excitation'):
        run()


def test_head_rejects_failed_optimizer_even_with_small_residuals(tmp_path, monkeypatch):
    run, _ = fixture(tmp_path, monkeypatch, optimizer_success=False)
    passed, result = run()
    assert not passed and result['holdout_complete']
