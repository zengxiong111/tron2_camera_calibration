#!/usr/bin/env python3
"""Left or right wrist camera calibration, with ROS 2 acquisition and offline solves."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
os.environ.setdefault("OPENCV_OPENCL_RUNTIME", "disabled")

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

if __package__:
    from . import calibration as common
    from .capture_stream import SshCaptureStream, capture_once
else:
    import calibration as common
    from capture_stream import SshCaptureStream, capture_once


DEFAULT_SESSION = Path.cwd() / "data" / "wrist_camera_session"


def camera_side(config: dict) -> str:
    robot = config["robot"]
    sides = {"wrist_roll_L_Link": "left", "wrist_roll_R_Link": "right"}
    side = sides.get(robot["mount_link"])
    if side is None:
        raise ValueError("the camera's fixed mount must be wrist_roll_L_Link or wrist_roll_R_Link")
    if robot.get("side", side) != side:
        raise ValueError("robot.side does not match the wrist mount link")
    if robot["camera_frame"] != f"{side}_wrist_camera_color_optical_frame":
        raise ValueError("camera_frame does not match the selected wrist mount")
    return side


def camera_frame_id(config: dict) -> str:
    return f"{camera_side(config)}_color_optical_frame"


def load_config(path: Path) -> dict:
    config = common.load_config(path)
    robot = config["robot"]
    side = camera_side(config)
    if config["capture"]["color_topic"] != f"/camera/{side}/color/image_resized/compressed":
        raise ValueError(f"the {side} wrist workflow requires the {side} resized color topic")
    source = robot["ros2_joint_names"]["left"] + robot["ros2_joint_names"]["right"]
    target = robot["arm_joint_names"]["left"] + robot["arm_joint_names"]["right"]
    if len(source) != 14 or len(set(source)) != 14 or len(target) != 14 or len(set(target)) != 14:
        raise ValueError("ROS 2 and URDF arm joint lists must each contain 14 unique names")
    return config


def arm_state(config: dict, joints: dict) -> list[float]:
    names = config["robot"]["ros2_joint_names"]
    source = names["left"] + names["right"]
    missing = [name for name in source if name not in joints]
    if missing:
        raise ValueError(f"ROS 2 joint state lacks {missing}")
    values = np.asarray([joints[name] for name in source], dtype=float)
    if not np.isfinite(values).all():
        raise ValueError("ROS 2 arm state contains non-finite positions")
    return values.tolist()



_MAX_JOINT_OFFSET_RAD = .25


def proximal_roll_joint(config: dict) -> tuple[str, int]:
    """Return the calibrated wrist's proximal roll name and measured q14 index."""
    side = camera_side(config)
    names = config["robot"]["arm_joint_names"]
    name = f"proximal_roll_{side[0].upper()}_Joint"
    if name not in names[side]:
        raise ValueError(f"the {side} wrist arm joint mapping lacks {name}")
    index = names[side].index(name) + (len(names["left"]) if side == "right" else 0)
    return name, index


def parse_joint_compensation(config: dict, value) -> tuple[str, int, float] | None:
    """Validate a saved wrist FK correction before applying it to measured joints."""
    if value is None:
        return None
    name, index = proximal_roll_joint(config)
    if not isinstance(value, dict) or value.get("joint_name") != name:
        raise ValueError(f"joint_compensation must target this wrist's {name}")
    saved_index = value.get("arm_q14_index", index)
    if type(saved_index) is not int or saved_index != index:
        raise ValueError("joint_compensation arm_q14_index does not match the configured joint order")
    offset = value.get("offset_rad")
    if (isinstance(offset, bool) or not isinstance(offset, (int, float)) or
            not math.isfinite(offset) or abs(offset) > _MAX_JOINT_OFFSET_RAD):
        raise ValueError("joint_compensation offset_rad must be finite and within ±0.25 rad")
    return name, index, float(offset)


def compensated_arm(arm_q14, compensation: tuple[str, int, float] | None):
    if compensation is None:
        return arm_q14
    _, index, offset = compensation
    corrected = list(arm_q14)
    corrected[index] += offset
    return corrected

def wrist_stream(config: dict, *, stationary: bool = False) -> SshCaptureStream:
    settings = config["capture"]
    side = camera_side(config)
    topic = settings["color_topic"]
    if topic != f"/camera/{side}/color/image_resized/compressed":
        raise ValueError(f"this {side} wrist workflow requires the {side} resized color topic")
    key = settings.get("ssh_identity_file")
    return SshCaptureStream(
        settings.get("host", "guest@10.192.1.4"), topic,
        ros_setup=settings.get("ros_setup", "/opt/ros/foxy/setup.bash"),
        ros_domain_id=int(settings.get("ros_domain_id", 0)),
        timeout_s=float(settings.get("timeout_s", 8)),
        max_skew_ms=min(float(settings.get("max_state_skew_ms", 100)),
                        float(config.get("quality", {}).get("max_state_skew_ms", 100))),
        identity_file=common.config_path(config, key) if key else None,
        joint_names=config["robot"]["ros2_joint_names"][side] if stationary else (),
        joint_topic=settings.get("joint_topic", "/joint_states"),
    )


def capture_pair(config: dict, *, stationary: bool = False) -> tuple[np.ndarray, dict]:
    image, frame = capture_once(wrist_stream(config, stationary=stationary), stationary=stationary)
    if frame.get("frame_id") != camera_frame_id(config):
        raise ValueError(f"unexpected {camera_side(config)} camera frame ID: {frame.get('frame_id')!r}")
    return image, frame


def check_frame(config: dict, frame: dict) -> list[float]:
    sync = frame.get("sensor_sync", {})
    image_ns, joint_ns = int(sync["image_stamp_ns"]), int(sync["joint_stamp_ns"])
    limit = float(config["capture"].get("max_state_skew_ms", 100))
    if abs(image_ns - joint_ns) / 1e6 > limit:
        raise ValueError("image and joint state exceed the synchronization limit")
    if frame.get("camera_frame_id") != camera_frame_id(config):
        raise ValueError("unexpected camera frame ID")
    joints = sync.get("joints", {})
    arm = arm_state(config, joints)
    if not np.allclose(arm, frame["arm_q14"], atol=1e-9, rtol=0):
        raise ValueError("saved arm_q14 does not match the named ROS 2 joints")
    return arm


def mount_matrix(config: dict, model, arm_q14) -> np.ndarray:
    positions = common.arm_positions(config, arm_q14)
    return model.matrix(config["robot"]["base_link"], config["robot"]["mount_link"], positions)


def nominal_matrix(config: dict, model) -> np.ndarray:
    return model.matrix(config["robot"]["mount_link"], config["robot"]["camera_frame"], {})


def check_model_consistency(config: dict, model) -> dict:
    robot = config["robot"]
    scene = common.MjcfKinematics(common.config_path(config, robot["model_xml"]))
    urdf = nominal_matrix(config, model)
    mjcf = scene.matrix(robot["mount_link"], robot["camera_frame"], {})
    translation = float(np.linalg.norm(urdf[:3, 3] - mjcf[:3, 3]))
    rotation = math.degrees(common.rotation_angle(urdf[:3, :3].T @ mjcf[:3, :3]))
    if translation > 1e-5 or rotation > .01:
        raise ValueError(f"URDF and MJCF {camera_side(config)} camera chains differ: {translation} m, {rotation} deg")
    return {"passed": True, "translation_m": translation, "rotation_deg": rotation}


def capture_command(config: dict, session: Path, count: int, append: bool, *,
                    auto: bool = False, preview_intrinsics: Path | None = None) -> None:
    if __package__:
        from .capture_session import run_capture
    else:
        from capture_session import run_capture

    if count < 1:
        raise ValueError("--count must be positive")
    side = camera_side(config)
    model = common.robot_kinematics(config)
    nominal = nominal_matrix(config, model)
    preview = common.read_json(preview_intrinsics) if preview_intrinsics else None

    def frame_for(_image, sample):
        frame = {
            "schema_version": common.SCHEMA_VERSION,
            "camera_id": f"{side}_wrist_color", "camera_frame_id": sample["frame_id"],
            "timestamp_s": time.time(), "arm_q14": arm_state(config, sample["joints"]),
            "sensor_sync": {key: value for key, value in sample.items() if key != "received_monotonic"},
        }
        check_frame(config, frame)
        return frame

    def nominal_pose(frame):
        return mount_matrix(config, model, frame["arm_q14"]) @ nominal

    with wrist_stream(config, stationary=auto) as stream:
        run_capture(config, session, count, append, auto, stream, frame_for, nominal_pose,
                    intrinsics=preview)


def vendor_arm_state(config: dict) -> list[float]:
    """Read controller state via optional tron2_env without exposing commands."""
    try:
        if __package__:
            from .adapters.arm_state import read_arm_q14
        else:
            from adapters.arm_state import read_arm_q14
    except ImportError as error:
        raise RuntimeError(
            "controller state probing requires the optional tron2_env package; "
            "offline wrist calibration does not."
        ) from error

    profile_path = common.config_path(config, config["capture"]["state_profile"])
    profile = common.read_json(profile_path)
    robot = profile["robot"]
    return read_arm_q14(robot, timeout_s=float(config["capture"].get("timeout_s", 8)))


def probe_command(config: dict, output: Path) -> None:
    before = None
    vendor_error = None
    try:
        before = vendor_arm_state(config)
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        vendor_error = str(error)
    image, sample = capture_pair(config)
    arm = arm_state(config, sample["joints"])
    check_frame(config, {"camera_frame_id": sample["frame_id"], "arm_q14": arm,
                         "sensor_sync": sample})
    after = None
    if before is not None:
        try:
            after = vendor_arm_state(config)
        except (OSError, RuntimeError, ValueError, KeyError) as error:
            vendor_error = str(error)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    image_path = output.with_suffix(".png")
    if not cv2.imwrite(str(image_path), image):
        raise OSError(f"cannot save {image_path}")
    mapping_check = {"available": before is not None and after is not None}
    if mapping_check["available"]:
        before_values, after_values, ros_values = map(np.asarray, (before, after, arm))
        stationary = float(np.max(np.abs(after_values - before_values)))
        difference = float(max(np.max(np.abs(ros_values - before_values)),
                               np.max(np.abs(ros_values - after_values))))
        mapping_check.update({"passed": stationary <= .005 and difference <= .005,
                              "vendor_motion_rad": stationary,
                              "max_ros2_vendor_difference_rad": difference,
                              "comparison": "ROS 2 named joints versus the controller arm_q14 used by head touch validation"})
    else:
        mapping_check["reason"] = vendor_error or "controller state was unavailable"
    report = {"schema_version": 1, "side": camera_side(config),
              "color_topic": config["capture"]["color_topic"], "camera_frame_id": sample["frame_id"],
              "image_stamp_ns": sample["image_stamp_ns"], "joint_stamp_ns": sample["joint_stamp_ns"],
              "state_skew_ms": abs(sample["image_stamp_ns"] - sample["joint_stamp_ns"]) / 1e6,
              "ros2_named_joints": sample["joints"], "arm_q14": arm,
              "mapping_check": mapping_check,
              "image": str(image_path.resolve())}
    common.write_json(output, report)
    print(json.dumps({"output": str(output), "image": str(image_path),
                      "state_skew_ms": report["state_skew_ms"], "mapping_check": mapping_check}, indent=2))


def pose_records(config, session, names, intrinsics, model):
    camera = np.asarray(intrinsics["camera_matrix"], dtype=float)
    distortion = np.asarray(intrinsics["distortion"], dtype=float)
    records, rejected = [], []
    for name in names:
        try:
            image, frame, corners, metrics = common.load_view(session / name, config)
            if "image_size" in intrinsics and [image.shape[1], image.shape[0]] != intrinsics["image_size"]:
                raise ValueError("calibration image size differs from wrist intrinsics")
            arm = check_frame(config, frame)
            if corners is None or not metrics.get("accepted"):
                raise ValueError("calibration board detection failed")
            objects = common.matched_board_points(config, metrics)
            board_to_camera, rms = common.solve_pnp(corners, camera, distortion, objects)
            if rms > float(config["quality"]["max_pnp_rms_px"]):
                raise ValueError(f"PnP RMS {rms:.3f} px exceeds limit")
            records.append({"name": name, "A": mount_matrix(config, model, arm),
                            "Y": board_to_camera, "pnp_rms_px": rms, "arm_q14": arm})
        except (KeyError, ValueError) as error:
            rejected.append({"view": name, "reason": str(error)})
    return records, rejected


def intrinsics_command(config, session, output):
    views = common.enumerate_views(session)
    if not views:
        raise ValueError("wrist camera session has no saved views")
    for path in views:
        frame = common.read_json(path / "frame.json")
        if frame.get("camera_frame_id") != camera_frame_id(config):
            raise ValueError(f"{path} is not a {camera_side(config)} wrist color frame")
    passed = common.intrinsics_command(config, session, output)
    result = common.read_json(output)
    result["camera_frame"] = config["robot"]["camera_frame"]
    result["color_topic"] = config["capture"]["color_topic"]
    common.write_json(output, result)
    return passed


def wrist_rotation_excitation(rotations) -> tuple[float, float]:
    """Match the wrist hand-eye solver's orientation span and second axis score."""
    if len(rotations) < 2:
        return 0.0, 0.0
    vectors = Rotation.from_matrix([rotations[0].T @ rotation for rotation in rotations[1:]]).as_rotvec()
    span = math.degrees(float(np.max(np.linalg.norm(vectors, axis=1))))
    singular_values = np.linalg.svd(vectors, compute_uv=False)
    return span, float(singular_values[1]) if len(singular_values) > 1 else 0.0


def _check_rotation_excitation(config, records):
    span, secondary = wrist_rotation_excitation([item["A"][:3, :3] for item in records])
    if span < float(config["quality"].get("min_mount_rotation_span_deg", 20)):
        raise ValueError(f"insufficient wrist orientation spread: {span:.1f} deg")
    if secondary < float(config["quality"].get("min_secondary_rotation_rad", .12)):
        raise ValueError("wrist rotations are nearly about one axis; vary at least two joint axes")
    return span, secondary


def _mounts_with_offset(config, model, records, joint, offset):
    name, index = joint
    return [mount_matrix(config, model, compensated_arm(item["arm_q14"], (name, index, offset)))
            for item in records]


def _fit_wrist(config, model, records, weight, joint):
    mounts = [item["A"] for item in records]
    observed = [item["Y"] for item in records]
    X, Z, solver = common.solve_handeye(mounts, observed, weight)
    if joint is None:
        return X, Z, solver, common.board_residuals(mounts, X, observed, Z), None

    def residual(parameters):
        mount_camera = common._unpack(parameters[:6])
        base_board_inverse = common.invert(common._unpack(parameters[6:12]))
        mounts = _mounts_with_offset(config, model, records, joint, parameters[-1])
        deltas = np.asarray([base_board_inverse @ base_mount @ mount_camera @ camera_board
                             for base_mount, camera_board in zip(mounts, observed)])
        angular = Rotation.from_matrix(deltas[:, :3, :3]).as_rotvec()
        return np.column_stack((deltas[:, :3, 3], angular * weight)).ravel()

    bound = _MAX_JOINT_OFFSET_RAD
    optimization = least_squares(
        residual, np.r_[common._pack(X), common._pack(Z), 0.0],
        bounds=(np.r_[np.full(12, -np.inf), -bound], np.r_[np.full(12, np.inf), bound]),
        loss="soft_l1", f_scale=.005, max_nfev=200, ftol=1e-10, xtol=1e-10, gtol=1e-10,
    )
    X, Z = common._unpack(optimization.x[:6]), common._unpack(optimization.x[6:12])
    offset = float(optimization.x[-1])
    mounts = _mounts_with_offset(config, model, records, joint, offset)
    # An offset that can be absorbed into either rigid transform is unobservable.
    nuisance, column = optimization.jac[:, :-1], optimization.jac[:, -1]
    coefficients, _, rank, _ = np.linalg.lstsq(nuisance, column, rcond=None)
    independent = float(np.linalg.norm(column - nuisance @ coefficients))
    sensitivity = independent / math.sqrt(len(records))
    relative_sensitivity = independent / max(float(np.linalg.norm(column)), np.finfo(float).eps)
    noise = float(np.linalg.norm(optimization.fun)) / math.sqrt(max(1, optimization.fun.size - 13))
    standard_error = noise / independent if independent > np.finfo(float).eps else None
    at_bound = abs(offset) >= bound - math.radians(.5)
    observable = bool(rank == 12 and sensitivity >= .001 and relative_sensitivity >= .001 and
                      standard_error is not None and standard_error <= math.radians(5))
    solver.update({"optimizer_success": bool(optimization.success), "optimizer_cost": float(optimization.cost),
                   "joint_offset_fit": {"observable": observable, "at_bound": at_bound,
                                        "limit_rad": bound, "conditional_sensitivity_m_per_rad": sensitivity,
                                        "relative_sensitivity": relative_sensitivity,
                                        "estimated_standard_error_rad": standard_error,
                                        "scope": "training_views_only"}})
    return X, Z, solver, common.board_residuals(mounts, X, observed, Z), offset


def extrinsics_command(config, session, intrinsics_path, output, *, fit_joint_offset=None):
    intrinsic_bytes = Path(intrinsics_path).read_bytes()
    intrinsics = json.loads(intrinsic_bytes)
    if not intrinsics.get("passed"):
        raise ValueError("intrinsics quality gates did not pass")
    if intrinsics.get("camera_frame") != config["robot"]["camera_frame"] or intrinsics.get("color_topic") != config["capture"]["color_topic"]:
        raise ValueError("intrinsics result does not belong to this wrist camera topic")
    common.check_intrinsics_pattern(config, intrinsics)
    train_names, holdout_names = intrinsics["training_views"], intrinsics.get("holdout_views", [])
    if (len(set(train_names)) != len(train_names) or len(set(holdout_names)) != len(holdout_names) or
            set(train_names).intersection(holdout_names)):
        raise ValueError("training and holdout views must be unique and disjoint")
    if fit_joint_offset not in (None, "proximal_roll"):
        raise ValueError("only a proximal_roll joint offset can be fitted")
    joint = proximal_roll_joint(config) if fit_joint_offset else None
    model = common.UrdfKinematics(common.config_path(config, config["robot"]["urdf"]))
    model_consistency = check_model_consistency(config, model)
    training, rejected = pose_records(config, session, train_names, intrinsics, model)
    quality = config["quality"]
    minimum = int(quality.get("min_extrinsic_views", 12))
    if len(training) < minimum:
        raise ValueError(f"only {len(training)} valid training views, require {minimum}: {rejected}")
    spread, secondary = _check_rotation_excitation(config, training)
    weight = float(quality.get("rotation_weight_m_per_rad", 0.1))
    X, Z, solver, residuals, offset = _fit_wrist(config, model, training, weight, joint)
    limit_m = float(quality["max_board_residual_m"])
    limit_rad = math.radians(float(quality["max_board_residual_deg"]))
    kept = [i for i, item in enumerate(residuals) if item["translation_m"] <= limit_m and item["rotation_rad"] <= limit_rad]
    outliers = [{"view": training[i]["name"], **item} for i, item in enumerate(residuals) if i not in kept]
    if len(kept) < minimum:
        raise ValueError("too many inconsistent wrist hand-eye samples")
    if outliers:
        training = [training[i] for i in kept]
        spread, secondary = _check_rotation_excitation(config, training)
        X, Z, solver, residuals, offset = _fit_wrist(config, model, training, weight, joint)

    holdout, holdout_rejected = pose_records(config, session, holdout_names, intrinsics, model)
    holdout_mounts = (_mounts_with_offset(config, model, holdout, joint, offset) if joint
                      else [item["A"] for item in holdout])
    holdout_errors = common.board_residuals(holdout_mounts, X, [item["Y"] for item in holdout], Z)
    train_report = [{"view": item["name"], "pnp_rms_px": item["pnp_rms_px"], **error} for item, error in zip(training, residuals)]
    holdout_report = [{"view": item["name"], "pnp_rms_px": item["pnp_rms_px"], **error} for item, error in zip(holdout, holdout_errors)]
    joint_fit = solver.get("joint_offset_fit")
    expected_holdout = max(1, int(quality.get("holdout_count", 6)))
    holdout_complete = len(holdout_report) == len(holdout_names) >= expected_holdout and not holdout_rejected
    passed = bool(solver["optimizer_success"] and holdout_complete and
                  (joint_fit is None or joint_fit["observable"] and not joint_fit["at_bound"]) and all(
                      item["translation_m"] <= limit_m and item["rotation_rad"] <= limit_rad
                      for item in train_report + holdout_report))
    nominal = nominal_matrix(config, model)
    result = {"schema_version": 1, "kind": f"sp_vision_{camera_side(config)}_wrist_extrinsics", "passed": passed,
              "side": camera_side(config), "intrinsics_sha256": hashlib.sha256(intrinsic_bytes).hexdigest(),
              "pattern": common.board_pattern(config),
              "mount_link": config["robot"]["mount_link"], "camera_frame": config["robot"]["camera_frame"],
              "T_wrist_roll_camera": X, "T_base_board": Z, "nominal_T_wrist_roll_camera": nominal,
              "calibrated_from_nominal": {"translation_m": float(np.linalg.norm(X[:3, 3] - nominal[:3, 3])),
                                          "rotation_deg": math.degrees(common.rotation_angle(nominal[:3, :3].T @ X[:3, :3]))},
              "training": train_report, "holdout": holdout_report, "holdout_complete": holdout_complete,
              "rejected": rejected + holdout_rejected, "outliers": outliers,
              "mount_rotation_span_deg": spread, "secondary_rotation_rad": secondary,
              "solver": solver, "model_consistency": model_consistency}
    if joint:
        name, index = joint
        result["joint_compensation"] = {"joint_name": name, "arm_q14_index": index,
                                        "offset_rad": offset, "offset_deg": math.degrees(offset),
                                        "usage_fk": "add offset_rad to the measured joint for FK"}
    common.write_json(output, result)
    print(json.dumps({"output": str(output), "passed": passed, "training": len(train_report),
                      "holdout": len(holdout_report), "holdout_complete": holdout_complete,
                      "max_training_mm": 1000 * max(item["translation_m"] for item in train_report),
                      "max_holdout_mm": 1000 * max(item["translation_m"] for item in holdout_report) if holdout_report else None,
                      "mount_rotation_span_deg": spread,
                      "joint_compensation": result.get("joint_compensation"), "joint_offset_fit": joint_fit}, indent=2))
    return passed


def select_validation_command(config, frame_dir, intrinsics_path, extrinsics_path, output, specified, reuse):
    if common.marker_board.is_marker_board(config["board"]):
        raise ValueError("select-validation expects a checkerboard; use board-check for an ArUco grid")
    intrinsics, extrinsics = common.read_json(intrinsics_path), common.read_json(extrinsics_path)
    if not intrinsics.get("passed") or not extrinsics.get("passed"):
        raise ValueError("intrinsics and extrinsics must pass before validation")
    if intrinsics.get("camera_frame") != config["robot"]["camera_frame"] or intrinsics.get("color_topic") != config["capture"]["color_topic"]:
        raise ValueError("intrinsics result does not belong to this wrist camera topic")
    if (extrinsics.get("kind") != f"sp_vision_{camera_side(config)}_wrist_extrinsics"
            or extrinsics.get("mount_link") != config["robot"]["mount_link"]
            or extrinsics.get("camera_frame") != config["robot"]["camera_frame"]):
        raise ValueError("extrinsics result does not belong to this wrist camera")
    common.check_intrinsics_pattern(config, intrinsics)
    image, frame, corners, metrics = common.load_view(frame_dir, config)
    if [image.shape[1], image.shape[0]] != intrinsics["image_size"]:
        raise ValueError("validation image size differs from wrist intrinsics")
    arm = check_frame(config, frame)
    if corners is None or not metrics.get("accepted"):
        raise ValueError("validation checkerboard detection failed")
    board_to_camera, rms = common.solve_pnp(corners, np.asarray(intrinsics["camera_matrix"], float),
                                            np.asarray(intrinsics["distortion"], float), common.board_points(config))
    if rms > float(config["quality"]["max_pnp_rms_px"]):
        raise ValueError("validation PnP RMS exceeds limit")
    if specified and reuse:
        raise ValueError("choose --corner or --reuse-selection")
    if reuse:
        indices = common.reused_corner_indices(config, reuse)
    elif specified:
        indices = common.selected_corner_indices(config, specified)
    else:
        indices = common.choose_corners(image, corners, config)
    model = common.UrdfKinematics(common.config_path(config, config["robot"]["urdf"]))
    compensation = parse_joint_compensation(config, extrinsics.get("joint_compensation"))
    corrected_arm = compensated_arm(arm, compensation)
    base_board = mount_matrix(config, model, corrected_arm) @ np.asarray(extrinsics["T_wrist_roll_camera"]) @ board_to_camera
    marked = common.draw_detection(image, corners, config, metrics, detailed=True)
    columns = int(config["board"]["columns"])
    points = []
    for order, index in enumerate(indices, 1):
        point = base_board @ np.r_[common.board_points(config)[index], 1]
        row, column = divmod(index, columns)
        points.append({"touch_order": order, "row": row, "column": column,
                       "pixel_uv": corners[index], "point_base_predicted_m": point[:3]})
        uv = tuple(np.rint(corners[index]).astype(int))
        cv2.circle(marked, uv, 12, (0, 0, 255), 3, cv2.LINE_AA)
        cv2.putText(marked, str(order), (uv[0] + 10, uv[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 255), 2)
    marked_path = Path(output).with_suffix(".png")
    marked_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(marked_path), marked):
        raise OSError(f"cannot save {marked_path}")
    common.write_json(output, {"schema_version": 1, "kind": "sp_vision_wrist_touch_selection",
                               "frame_dir": str(Path(frame_dir).resolve()), "arm_q14": arm,
                               "joint_compensation": extrinsics.get("joint_compensation"),
                               "T_camera_board": board_to_camera, "T_base_board": base_board,
                               "pnp_rms_px": rms, "corners": points, "marked_image": str(marked_path.resolve())})
    print(json.dumps({"output": str(output), "corners": [[p["row"], p["column"]] for p in points]}, indent=2))


def validate_command(config, selection_path, side, state_paths, tcp_path, output):
    selection = common.read_json(selection_path)
    if selection.get("kind") != "sp_vision_wrist_touch_selection":
        raise ValueError("selection was not made from a wrist camera image")
    points = selection.get("corners", [])
    if len(points) != 3 or len(state_paths) != 3:
        raise ValueError("three selected corners and three touch states are required")
    if tcp_path:
        pivot = common.read_json(tcp_path)
        if pivot.get("kind") != "sp_vision_tcp_pivot" or pivot.get("side") != side:
            raise ValueError("TCP pivot result must match the selected touch arm")
    tip = common.tcp_tip(config, tcp_path)
    model = common.UrdfKinematics(common.config_path(config, config["robot"]["urdf"]))
    results = []
    for point, path in zip(points, state_paths):
        state = common.read_json(path)
        touched = common.wrist_matrix(config, model, state["arm_q14"], side) @ np.r_[tip, 1]
        predicted = np.asarray(point["point_base_predicted_m"], float)
        error = float(np.linalg.norm(touched[:3] - predicted))
        results.append({"row": point["row"], "column": point["column"], "state": str(path),
                        "point_base_predicted_m": predicted, "point_base_touched_m": touched[:3], "error_m": error})
    limit = float(config["quality"].get("max_touch_error_m", .01))
    passed = max(item["error_m"] for item in results) <= limit
    common.write_json(output, {"schema_version": 1, "kind": "sp_vision_wrist_touch_validation",
                               "passed": passed, "side": side, "tip_in_wrist_m": tip, "points": results,
                               "max_error_m": max(item["error_m"] for item in results), "limit_m": limit})
    print(json.dumps({"output": str(output), "passed": passed,
                      "errors_mm": [1000 * item["error_m"] for item in results]}, indent=2))
    return passed


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--config", type=Path, default=Path(__file__).resolve().parent / "configs" / "wrist_config.example.json")
    commands = result.add_subparsers(dest="command", required=True)
    probe = commands.add_parser("probe", help="save one camera frame and named ROS 2 joint state")
    probe.add_argument("--output", type=Path)
    capture = commands.add_parser("capture")
    common.add_board_arguments(capture)
    capture.add_argument("--session", type=Path)
    capture.add_argument("--count", type=int, default=40)
    capture.add_argument("--append", action="store_true", help="continue an existing session")
    capture.add_argument("--auto", action="store_true", help="capture settled, distinct poses hands-free")
    capture.add_argument("--preview-intrinsics", type=Path, help="optional matching RGB intrinsics for corner orientation")
    intrinsic = commands.add_parser("intrinsics")
    common.add_board_arguments(intrinsic)
    intrinsic.add_argument("--session", type=Path)
    intrinsic.add_argument("--output", type=Path)
    extrinsic = commands.add_parser("extrinsics")
    common.add_board_arguments(extrinsic)
    extrinsic.add_argument("--session", type=Path)
    extrinsic.add_argument("--intrinsics", type=Path)
    extrinsic.add_argument("--output", type=Path)
    extrinsic.add_argument("--fit-joint-offset", choices=("proximal_roll",),
                           help="jointly fit a shoulder-roll model offset using training views only")
    pivot = commands.add_parser("pivot", help="fit a TCP tip from fixed-point touch states")
    pivot.add_argument("--side", choices=("left", "right"), help="touch arm (defaults to the camera side)")
    pivot.add_argument("--states", required=True, nargs="+", type=Path)
    pivot.add_argument("--output", type=Path)
    selection = commands.add_parser("select-validation")
    common.add_board_arguments(selection)
    selection.add_argument("--frame", required=True, type=Path)
    selection.add_argument("--intrinsics", type=Path)
    selection.add_argument("--extrinsics", type=Path)
    selection.add_argument("--corner", action="append", type=common.parse_corner)
    selection.add_argument("--reuse-selection", type=Path)
    selection.add_argument("--output", type=Path)
    validation = commands.add_parser("validate")
    validation.add_argument("--selection", type=Path)
    validation.add_argument("--side", choices=("left", "right"), help="touch arm (defaults to the camera side)")
    validation.add_argument("--states", required=True, type=Path, nargs=3)
    validation.add_argument("--tcp", type=Path)
    validation.add_argument("--output", type=Path)
    state = commands.add_parser("state", help="record one read-only controller arm/head state as JSON")
    state.add_argument(
        "--output",
        required=True,
        type=Path,
        help="destination state JSON, for example data/wrist_camera_session/tcp/pose-01.json",
    )
    return result


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    config = load_config(args.config)
    common.apply_board_arguments(config, args)
    default_session = (DEFAULT_SESSION if camera_side(config) == "right"
                       else DEFAULT_SESSION.with_name("left_wrist_camera_session"))
    session = getattr(args, "session", None) or default_session
    if hasattr(args, "session"):
        args.session = session
    for name, filename in (("intrinsics", "wrist_intrinsics.json"),
                           ("extrinsics", "wrist_extrinsics.json"),
                           ("selection", "wrist_selection.json")):
        if hasattr(args, name) and getattr(args, name) is None:
            setattr(args, name, session / filename)
    outputs = {"probe": "state-probe.json", "intrinsics": "wrist_intrinsics.json",
               "extrinsics": "wrist_extrinsics.json", "pivot": "tcp/wrist_tcp_pivot.json",
               "select-validation": "wrist_selection.json", "validate": "wrist_validation.json"}
    if args.command in outputs and args.output is None:
        args.output = session / outputs[args.command]
    if args.command == "probe":
        probe_command(config, args.output)
    elif args.command == "capture":
        capture_command(config, args.session, args.count, args.append, auto=args.auto,
                        preview_intrinsics=args.preview_intrinsics)
    elif args.command == "intrinsics":
        return 0 if intrinsics_command(config, args.session, args.output) else 1
    elif args.command == "extrinsics":
        options = {"fit_joint_offset": args.fit_joint_offset} if args.fit_joint_offset else {}
        return 0 if extrinsics_command(config, args.session, args.intrinsics, args.output, **options) else 1
    elif args.command == "pivot":
        return 0 if common.pivot_command(config, args.side or camera_side(config), args.states, args.output) else 1
    elif args.command == "select-validation":
        select_validation_command(config, args.frame, args.intrinsics, args.extrinsics,
                                  args.output, args.corner, args.reuse_selection)
    elif args.command == "validate":
        return 0 if validate_command(config, args.selection, args.side or camera_side(config), args.states,
                                     args.tcp, args.output) else 1
    elif args.command == "state":
        common.state_command(config, args.output)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, cv2.error) as error:
        print(f"error: {error}", file=sys.stderr)
        sys.exit(2)
