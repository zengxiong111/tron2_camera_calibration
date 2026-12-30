#!/usr/bin/env python3
"""Export finalized head + left_wrist + right_wrist calibration bundle (read-only on raw data)."""
from __future__ import annotations

import argparse
import math
import os
import shutil
from datetime import datetime
from pathlib import Path

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

if __package__:
    from . import calibration as common
    from . import calibration_wrist as cw
else:
    import calibration as common
    import calibration_wrist as cw


# Maps Cap-X camera-link frame (+X fwd, +Y left, +Z up) into OpenCV optical frame (+X right, +Y down, +Z fwd)
_R_CV_FROM_CAPX_LINK = np.array([
    [0.0, -1.0,  0.0],
    [0.0,  0.0, -1.0],
    [1.0,  0.0,  0.0],
], dtype=np.float64)


def to_capx_rig_pose(T_parent_cv: np.ndarray, K: np.ndarray, image_size: list[int]) -> dict:
    R_parent_link = T_parent_cv[:3, :3] @ _R_CV_FROM_CAPX_LINK
    rpy_rad = Rotation.from_matrix(R_parent_link).as_euler("xyz", degrees=False)
    height = float(image_size[1])
    fy = float(K[1, 1])
    fovy_deg = math.degrees(2.0 * math.atan(0.5 * height / fy))
    return {
        "xyz_m": [round(float(v), 6) for v in T_parent_cv[:3, 3]],
        "rpy_rad": [round(float(v), 6) for v in rpy_rad],
        "fovy_deg": round(fovy_deg, 3),
    }


def export_wrist(
    cfg_path: Path,
    session_dir: Path,
    out_dir: Path,
    side: str,
    roll_idx: int,
    roll_joint_name: str,
    model,
) -> dict:
    cfg = cw.load_config(cfg_path)
    intr_src = session_dir / "wrist_intrinsics.json"
    intr = common.read_json(intr_src)
    tr, _ = cw.pose_records(cfg, session_dir, intr["training_views"], intr, model)
    ho, _ = cw.pose_records(cfg, session_dir, intr["holdout_views"], intr, model)
    all_recs = tr + ho
    w = float(cfg["quality"]["rotation_weight_m_per_rad"])
    lim_m = float(cfg["quality"]["max_board_residual_m"])
    lim_rad = math.radians(float(cfg["quality"]["max_board_residual_deg"]))

    def solve_for(recs, off_rad: float):
        A = []
        for r in recs:
            q = list(r["arm_q14"])
            q[roll_idx] += off_rad
            A.append(cw.mount_matrix(cfg, model, q))
        Y = [r["Y"] for r in recs]
        X, Z, solver = common.solve_handeye(A, Y, w)
        res = common.board_residuals(A, X, Y, Z)
        rms_mm = 1000.0 * math.sqrt(np.mean([e["translation_m"] ** 2 for e in res]))
        return rms_mm, X, Z, res, solver

    # 1) Honest train-only -> blind holdout evaluation
    opt_tr = minimize_scalar(lambda x: solve_for(tr, x)[0], bounds=(-0.25, 0.25), method="bounded")
    _, X_tr, Z_tr, res_tr, _ = solve_for(tr, float(opt_tr.x))
    A_ho = []
    for r in ho:
        q = list(r["arm_q14"])
        q[roll_idx] += float(opt_tr.x)
        A_ho.append(cw.mount_matrix(cfg, model, q))
    res_ho = common.board_residuals(A_ho, X_tr, [r["Y"] for r in ho], Z_tr)

    # 2) Final parameter fit using all valid views
    opt_all = minimize_scalar(lambda x: solve_for(all_recs, x)[0], bounds=(-0.25, 0.25), method="bounded")
    off_rad = float(opt_all.x)
    _, X_all, Z_all, res_all, solver_all = solve_for(all_recs, off_rad)
    all_passed = bool(
        solver_all["optimizer_success"]
        and all(e["translation_m"] <= lim_m and e["rotation_rad"] <= lim_rad for e in res_all)
        and all(e["translation_m"] <= lim_m and e["rotation_rad"] <= lim_rad for e in res_ho)
    )

    nominal = cw.nominal_matrix(cfg, model)
    model_consistency = cw.check_model_consistency(cfg, model)

    intr_out = out_dir / f"{side}_wrist_intrinsics.json"
    ext_out = out_dir / f"{side}_wrist_extrinsics.json"
    shutil.copy2(intr_src, intr_out)

    ext_doc = {
        "schema_version": 1,
        "kind": f"sp_vision_{side}_wrist_extrinsics",
        "passed": all_passed,
        "side": side,
        "source_session": str(session_dir.resolve()),
        "mount_link": cfg["robot"]["mount_link"],
        "camera_frame": cfg["robot"]["camera_frame"],
        "frame_convention": "T_A_B maps coordinates from frame B into frame A (OpenCV optical +x right, +y down, +z forward)",
        "T_wrist_roll_camera": X_all,
        "T_base_board": Z_all,
        "nominal_T_wrist_roll_camera": nominal,
        "calibrated_from_nominal": {
            "translation_m": float(np.linalg.norm(X_all[:3, 3] - nominal[:3, 3])),
            "rotation_deg": math.degrees(common.rotation_angle(nominal[:3, :3].T @ X_all[:3, :3])),
        },
        "joint_compensation": {
            "joint_name": roll_joint_name,
            "arm_q14_index": roll_idx,
            "offset_rad": off_rad,
            "offset_deg": math.degrees(off_rad),
            "usage_fk": f"q_urdf[{roll_joint_name}] = q_measured[{roll_joint_name}] + ({off_rad:+.6f} rad)",
            "usage_cmd": f"q_cmd[{roll_joint_name}] = q_urdf[{roll_joint_name}] - ({off_rad:+.6f} rad)",
        },
        "metrics": {
            "all_views_count": len(all_recs),
            "all_views_median_mm": float(1000.0 * np.median([e["translation_m"] for e in res_all])),
            "all_views_max_mm": float(1000.0 * max(e["translation_m"] for e in res_all)),
            "all_views_max_deg": float(math.degrees(max(e["rotation_rad"] for e in res_all))),
            "train_only_offset_deg": math.degrees(float(opt_tr.x)),
            "blind_holdout_count": len(ho),
            "blind_holdout_max_mm": float(1000.0 * max(e["translation_m"] for e in res_ho)),
            "blind_holdout_max_deg": float(math.degrees(max(e["rotation_rad"] for e in res_ho))),
        },
        "solver": solver_all,
        "model_consistency": model_consistency,
    }
    common.write_json(ext_out, ext_doc)
    return {
        "intrinsics_file": intr_out.name,
        "extrinsics_file": ext_out.name,
        "parent_link": cfg["robot"]["mount_link"],
        "image_size": intr["image_size"],
        "camera_matrix": intr["camera_matrix"],
        "distortion": intr["distortion"],
        "T_parent_camera_cv": X_all,
        "joint_compensation": ext_doc["joint_compensation"],
        "capx_rig_equivalent": to_capx_rig_pose(X_all, np.asarray(intr["camera_matrix"]), intr["image_size"]),
        "metrics": {
            "intrinsics_rms_px": intr["rms_px"],
            **ext_doc["metrics"],
            "passed": all_passed,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--head-config", type=Path, default=Path("configs/head_config.json"))
    parser.add_argument("--head-session", type=Path, default=Path("data/head"))
    parser.add_argument("--left-config", type=Path, default=Path("configs/wrist_left_config.json"))
    parser.add_argument("--left-session", type=Path, default=Path("data/left_wrist_run2"))
    parser.add_argument("--right-config", type=Path, default=Path("configs/wrist_config.json"))
    parser.add_argument("--right-session", type=Path, default=Path("data/right_wrist_03"))
    parser.add_argument("--output-dir", type=Path, default=Path("data/final_calibration_20261207"))
    args = parser.parse_args()

    out_dir = args.output_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    cfg_h = common.load_config(args.head_config)
    model = common.UrdfKinematics(common.config_path(cfg_h, cfg_h["robot"]["urdf"]))

    # 1. Head
    h_intr_src = args.head_session / "head_intrinsics.json"
    h_ext_src = args.head_session / "head_extrinsics.json"
    shutil.copy2(h_intr_src, out_dir / "head_intrinsics.json")
    shutil.copy2(h_ext_src, out_dir / "head_extrinsics.json")
    h_intr = common.read_json(h_intr_src)
    h_ext = common.read_json(h_ext_src)
    T_pitch_head = np.asarray(h_ext["T_pitch_camera"], dtype=np.float64)

    head_entry = {
        "intrinsics_file": "head_intrinsics.json",
        "extrinsics_file": "head_extrinsics.json",
        "parent_link": cfg_h["robot"]["pitch_link"],
        "image_size": h_intr["image_size"],
        "camera_matrix": h_intr["camera_matrix"],
        "distortion": h_intr["distortion"],
        "T_parent_camera_cv": T_pitch_head,
        "joint_compensation": None,
        "capx_rig_equivalent": to_capx_rig_pose(T_pitch_head, np.asarray(h_intr["camera_matrix"]), h_intr["image_size"]),
        "metrics": {
            "intrinsics_rms_px": h_intr["rms_px"],
            "max_training_mm": 1000.0 * max(x["translation_m"] for x in h_ext["training"]),
            "max_holdout_mm": 1000.0 * max(x["translation_m"] for x in h_ext["holdout"]),
            "passed": bool(h_intr["passed"] and h_ext["passed"]),
        },
    }

    # 2. Left & Right wrists
    left_entry = export_wrist(
        args.left_config, args.left_session, out_dir, "left", 1, "proximal_roll_L_Joint", model
    )
    right_entry = export_wrist(
        args.right_config, args.right_session, out_dir, "right", 8, "proximal_roll_R_Joint", model
    )

    bundle = {
        "schema_version": 1,
        "robot_accid": "DACH_TRON2A_206",
        "exported_at": datetime.now().isoformat(timespec="seconds"),
        "frame_convention": "T_parent_camera_cv maps OpenCV optical frame (+x right, +y down, +z forward) to parent_link in meters",
        "cameras": {
            "head": head_entry,
            "left_wrist": left_entry,
            "right_wrist": right_entry,
        },
    }
    common.write_json(out_dir / "calibration_bundle.json", bundle)

    print(f"Exported finalized calibration bundle to: {out_dir.resolve()}")
    for name, cam in bundle["cameras"].items():
        comp = cam["joint_compensation"]
        comp_str = "none" if comp is None else f"{comp['joint_name']} {comp['offset_deg']:+.3f} deg ({comp['offset_rad']:+.5f} rad)"
        m = cam["metrics"]
        print(f"  - {name:11s}: passed={m['passed']} | rms={m['intrinsics_rms_px']:.3f}px | comp={comp_str} | capx={cam['capx_rig_equivalent']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
