"""Check a fixed board in all three cameras. All live inputs are read-only."""
from __future__ import annotations

import argparse
from itertools import combinations
import math
import os
from pathlib import Path
import sys

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

import cv2
import numpy as np

from . import calibration as common
from . import calibration_wrist as wrist
from . import capture_head_ros2 as head_ros2
from . import wrist_in_head_overlay as visual
from .calibration_bundle import CAMERAS, add_config_arguments, load_calibrations


def live_triplet(calibrations, args):
    from .tri_capture import capture_triplet

    head_cal = calibrations["left"]
    head_config = dict(head_cal.head_config)
    head_config["capture"] = dict(head_config.get("capture", {}), profile=args.profile.resolve(strict=True))
    # The wrist configurations already specify the sensor host used by all three cameras.
    if args.host is None:
        hosts = {cal.config["capture"].get("host") for cal in calibrations.values()}
        if len(hosts) != 1:
            raise ValueError("wrist profiles use different ROS 2 SSH hosts; specify --host")
        args.host = hosts.pop()
    source = head_ros2.settings(head_config, args)
    source["timeout_s"] = args.timeout
    source["max_skew_ms"] = args.max_skew_ms
    topics = {"head": source.pop("topic")}
    joints = set(head_cal.head_names)
    for side, cal in calibrations.items():
        topics[f"{side}_wrist"] = cal.config["capture"]["color_topic"]
        joints.update(cal.arm_names)
    images, records = capture_triplet(topics=topics, joint_names=sorted(joints), **source)
    expected = {f"{side}_wrist": wrist.camera_frame_id(cal.config) for side, cal in calibrations.items()}
    if topics["head"] == head_ros2.HEAD_TOPIC:
        expected["head"] = "top_color_optical_frame"
    for name, frame in expected.items():
        if records[name].get("frame_id") != frame:
            raise ValueError(f"{name} stream does not report its expected frame ID {frame}")
    return images, records


def saved_views(views):
    images, records = {}, {}
    for name, view in zip(CAMERAS, views):
        frame = common.read_json(view / "frame.json")
        sync = frame["sensor_sync"]
        if name == "head" and "color_timestamp_ns" in sync:
            stamps = sync["color_timestamp_ns"] / 1e6, sync["joint_timestamp_ns"] / 1e6
        elif name == "head":
            stamps = sync["color_timestamp_ms"], sync["joint_timestamp_ms"]
        else:
            stamps = sync["image_stamp_ns"] / 1e6, sync["joint_stamp_ns"] / 1e6
        images[name] = cv2.imread(str(view / "color.png"), cv2.IMREAD_COLOR)
        records[name] = {"image_stamp_ms": stamps[0], "joint_stamp_ms": stamps[1], "frame": frame}
    return images, records


def replay_triplet(directory):
    old = common.read_json(directory / "tri-check.json")
    images = {}
    for name in CAMERAS:
        path = directory / f"{name}-color.png"
        if visual.sha256(path) != old["capture"][name]["color_sha256"]:
            raise ValueError(f"{name} image has changed since capture")
        images[name] = cv2.imread(str(path), cv2.IMREAD_COLOR)
    return images, old["capture"], old.get("source") == "live" or old.get("synchronized_capture") is True


def camera_poses(calibrations, records):
    poses = {}
    for name in CAMERAS:
        head = name == "head"
        calibration = calibrations["left" if head else name.split("_")[0]]
        record = records[name]
        frame = record.get("frame")
        if frame is None:
            wrist_pose, head_pose = calibration.camera_poses(record["joints"])
            poses[name] = head_pose if head else wrist_pose
        elif head:
            common.check_frame_sync(frame, calibration.head_config)
            poses[name] = common.head_matrix(calibration.head_config, calibration.head_model,
                                             frame["head_q2"]) @ calibration.head_mount
        else:
            q = wrist.check_frame(calibration.config, frame)
            q = wrist.compensated_arm(q, calibration.joint_compensation)
            poses[name] = wrist.mount_matrix(calibration.config, calibration.model, q) @ calibration.wrist_mount
    return poses


def rectify_identity(observation, reference):
    """Use the estimated fixed board rotation to resolve checkerboard half-turns."""
    def angle(candidate):
        return common.rotation_angle(reference[:3, :3].T @ candidate["board_pose"][:3, :3])
    ranked = sorted(observation, key=angle)
    if len(ranked) > 1 and math.isclose(angle(ranked[0]), angle(ranked[1]), abs_tol=math.radians(10)):
        raise ValueError("checkerboard corner assignment is ambiguous")
    return ranked[0]


def reprojection(reference, target):
    board_to_target = common.invert(target["camera_pose"]) @ reference["board_pose"]
    points = target["objects"] @ board_to_target[:3, :3].T + board_to_target[:3, 3]
    if not np.isfinite(points).all() or np.any(points[:, 2] <= 0):
        raise ValueError("cross-projected board contains invalid or behind-camera points")
    uv = cv2.projectPoints(points, np.zeros(3), np.zeros(3), target["K"], target["D"])[0].reshape(-1, 2)
    errors = np.linalg.norm(uv - target["corners"], axis=1)
    if not np.isfinite(errors).all():
        raise ValueError("non-finite cross-projection")
    return {"rms_px": float(np.sqrt(np.mean(errors**2))), "max_px": float(errors.max())}


def _candidates(config, corners, metrics, camera_pose, k, distortion, tagged):
    objects = common.matched_board_points(config, metrics)
    orders = (corners,) if tagged else (corners, corners[::-1].copy())
    variants = []
    for index, points in enumerate(orders):
        transform, rms = common.solve_pnp(points, k, distortion, objects)
        variants.append({"corners": points, "objects": objects, "K": k, "D": distortion,
                         "camera_pose": camera_pose, "board_pose": camera_pose @ transform,
                         "pnp_rms_px": rms, "reversed_for_comparison": bool(index)})
    return variants


def check(args, calibrations, images, records, source, synchronized):
    stamps, native_stamps = [], []
    for name in CAMERAS:
        record = records[name]
        pair = record["image_stamp_ms"], record["joint_stamp_ms"]
        exact = record.get("image_stamp_ns"), record.get("joint_stamp_ns")
        if all(type(stamp) is int and stamp > 0 for stamp in exact):
            state_skew = abs(exact[0] - exact[1]) / 1e6
            native_stamps.append(exact[0])
        else:
            state_skew = abs(pair[0] - pair[1])
        if not all(math.isfinite(stamp) and stamp > 0 for stamp in pair) or state_skew > args.max_skew_ms:
            raise ValueError(f"{name} has invalid or unsynchronized image/feedback timestamps")
        stamps.append(pair[0])
    if len(native_stamps) == len(CAMERAS):
        skew = (max(native_stamps) - min(native_stamps)) / 1e6
    else:
        skew = max(stamps) - min(stamps)
    if synchronized and skew > args.max_skew_ms:
        raise ValueError("live image timestamps exceed the three-camera skew limit")
    poses = camera_poses(calibrations, records)
    head_cal = calibrations["left"]
    specs = {"head": (head_cal.head_config, head_cal.size, head_cal.k, head_cal.distortion)}
    for side, cal in calibrations.items():
        specs[f"{side}_wrist"] = (cal.config, cal.wrist_size, cal.wrist_k, cal.wrist_distortion)
    report = {"schema_version": 1, "source": source, "synchronized_capture": synchronized,
              "image_skew_ms": skew, "capture": records, "read_only": True,
              "accuracy_verified": False, "cameras": {}, "cross_camera": {}, "calibration": str(args.bundle.resolve())}
    observations = {}
    for name, (config, size, k, distortion) in specs.items():
        image = images[name]
        if image is None or image.shape[1::-1] != size:
            raise ValueError(f"{name} image size does not match its calibration {size}")
        config = dict(config, board=dict(config["board"]))
        common.apply_board_arguments(config, args)
        pattern = common.board_pattern(config)
        if name == "head":
            report["board_pattern"] = pattern
        else:
            common.check_board_pattern({"board": report["board_pattern"]}, pattern, name)
        tagged = common.marker_board.is_marker_board(pattern)
        path = args.output / f"{name}-color.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(f"cannot save {path}")
        records[name]["color_sha256"] = visual.sha256(path)
        flip = bool(records[name].get("frame", {}).get("corner_order_reversed_180", False)) and not tagged
        corners, metrics = common.detect_board(image, config, flip)
        drawing = common.draw_detection(image, corners, config, metrics)
        if not cv2.imwrite(str(args.output / f"{name}-corners.png"), drawing):
            raise OSError(f"cannot save {name} detection preview")
        limit = float(config["quality"].get("max_pnp_rms_px", 1.5))
        result = {"passed": False, "detection": metrics, "pnp_limit_px": limit}
        report["cameras"][name] = result
        if corners is None or not metrics.get("accepted"):
            result["status"] = "board_detection_rejected"
            continue
        try:
            candidates = _candidates(config, corners, metrics, poses[name], k, distortion, tagged)
        except (ValueError, cv2.error) as error:
            result.update(status="pose_failed", error=str(error))
            continue
        result["pnp_rms_px"] = candidates[0]["pnp_rms_px"]
        result["passed"] = math.isfinite(result["pnp_rms_px"]) and result["pnp_rms_px"] <= limit
        result["status"] = "within_limits" if result["passed"] else "reprojection_exceeds_limit"
        if result["passed"]:
            observations[name] = candidates
    accepted_time = synchronized or args.assume_static_board
    aligned = {}
    if observations and accepted_time:
        reference = next(iter(observations.values()))[0]["board_pose"]
        for name, candidates in observations.items():
            try:
                aligned[name] = rectify_identity(candidates, reference)
                report["cameras"][name]["reversed_for_comparison"] = aligned[name]["reversed_for_comparison"]
            except ValueError as error:
                report["cameras"][name].update(corner_identity_error=str(error))
    for first, second in combinations(CAMERAS, 2):
        row = {"passed": False}
        report["cross_camera"][f"{first}__{second}"] = row
        if first not in aligned or second not in aligned:
            row["status"] = "missing_or_ambiguous_board" if accepted_time else "fixed_board_not_confirmed"
            continue
        a, b = aligned[first], aligned[second]
        delta = common.invert(a["board_pose"]) @ b["board_pose"]
        quality = [specs[name][0]["quality"] for name in (first, second)]
        limits = {"translation_mm": min(q.get("max_board_residual_m", .015) for q in quality) * 1000,
                  "rotation_deg": min(q.get("max_board_residual_deg", 2.) for q in quality)}
        row.update(translation_mm=float(np.linalg.norm(delta[:3, 3]) * 1000),
                   rotation_deg=math.degrees(common.rotation_angle(delta[:3, :3])), limits=limits)
        try:
            row["cross_projection"] = {f"{first}_to_{second}": reprojection(a, b),
                                       f"{second}_to_{first}": reprojection(b, a)}
        except (ValueError, cv2.error) as error:
            row.update(status="cross_projection_failed", error=str(error))
            continue
        row["passed"] = all(row[key] <= value for key, value in limits.items())
        row["status"] = "within_limits" if row["passed"] else "relative_pose_exceeds_limits"
    report["corner_identity"] = "marker IDs or nearest base-frame checkerboard half-turn"
    report["passed"] = all(row["passed"] for row in (*report["cameras"].values(), *report["cross_camera"].values()))
    return report


def print_report(report):
    print("Camera             board PnP RMS    status")
    for name, row in report["cameras"].items():
        error = f"{row['pnp_rms_px']:.3f} px" if "pnp_rms_px" in row else "—"
        print(f"{name:18} {error:15} {row['status']}")
    print("Camera pair                          mm       deg      cross RMS px (A→B / B→A)")
    for name, row in report["cross_camera"].items():
        if "cross_projection" in row:
            pixels = " / ".join(f"{value['rms_px']:.2f}" for value in row["cross_projection"].values())
            print(f"{name:35} {row['translation_mm']:7.2f}  {row['rotation_deg']:7.2f}  {pixels}  {row['status']}")
        else:
            print(f"{name:35} {row['status']}")
    print("PASS: relative geometry" if report["passed"] else "NOT PASSED: inspect the rows above")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_config_arguments(parser)
    common.add_board_arguments(parser)
    parser.add_argument("--bundle", type=Path, required=True, help="three-camera calibration bundle")
    parser.add_argument("--output", type=Path, required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--profile", type=Path, help="live camera profile, read via ROS 2 SSH")
    source.add_argument("--capture", type=Path, help="replay a previous tri-check output")
    source.add_argument("--views", type=Path, nargs=3, metavar=("HEAD", "LEFT", "RIGHT"), help="saved calibration views")
    parser.add_argument("--assume-static-board", action="store_true",
                        help="confirm that the board stayed fixed in base for separate recorded views")
    head_ros2.add_ssh_arguments(parser)
    parser.add_argument("--timeout", type=float, default=10.)
    parser.add_argument("--max-skew-ms", type=float, default=30.)
    args = parser.parse_args(argv)
    try:
        if any(not math.isfinite(value) or value <= 0 for value in (args.timeout, args.max_skew_ms)):
            raise ValueError("time limits must be finite and positive")
        if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
            raise ValueError("tri-check output must be a new or empty directory")
        cameras = load_calibrations(args.bundle, args.head_config, args.left_config, args.right_config)
        if args.profile:
            images, records = live_triplet(cameras, args)
            source_mode, synchronized = "live", True
        elif args.capture:
            images, records, synchronized = replay_triplet(args.capture)
            source_mode = "replay"
        else:
            images, records = saved_views(args.views)
            source_mode, synchronized = "saved_views", False
        args.output.mkdir(parents=True, exist_ok=True)
        report = check(args, cameras, images, records, source_mode, synchronized)
        report["assume_static_board"] = args.assume_static_board
        common.write_json(args.output / "tri-check.json", report)
        print_report(report)
        return 0 if report["passed"] else 1
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, KeyError, RuntimeError, cv2.error) as error:
        print(f"Tri-check unavailable: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
