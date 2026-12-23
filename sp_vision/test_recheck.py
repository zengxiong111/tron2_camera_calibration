"""Regressions for three-camera time matching and checkerboard symmetry."""
import numpy as np

from sp_vision import calibration as common
from sp_vision import recheck


def test_relative_checkerboard_assignment_and_bidirectional_reprojection():
    board_pose = common.transform(translation=[.02, .04, .6])
    K = np.array([[400., 0., 320.], [0., 400., 240.], [0., 0., 1.]])
    D = np.zeros(5)
    config = {"board": {"columns": 7, "rows": 10, "square_m": .015}}
    pts = common.board_points(config)

    def observations(camera_x, invert_corner_order):
        camera = common.transform(translation=[camera_x, 0., 0.])
        local = pts + (common.invert(camera) @ board_pose)[:3, 3]
        uv = local[:, :2] / local[:, 2:] * 400. + np.array([320., 240.])
        if invert_corner_order:
            uv = uv[::-1].copy()
        return recheck._candidates(config, uv, {}, camera, K, D, False)

    head = observations(0., False)[0]
    wrist = recheck.rectify_identity(observations(.1, True), head["board_pose"])
    assert wrist["reversed_for_comparison"]
    assert recheck.reprojection(head, wrist)["rms_px"] < 1e-4
    assert recheck.reprojection(wrist, head)["rms_px"] < 1e-4
