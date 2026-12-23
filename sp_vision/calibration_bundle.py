"""Package passed results for the head and both wrist cameras without refitting."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from pathlib import Path
import math
import shutil
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation

from . import calibration as common
from .wrist_in_head_overlay import Calibration, HEAD_CONFIG, WRIST_CONFIG, sha256


CAMERAS = ("head", "left_wrist", "right_wrist")
LEFT_CONFIG = common.package_path("configs/wrist_left_config.example.json")
FRAME_CONVENTION = ("T_parent_camera_cv maps OpenCV optical frame (+x right, +y down, +z forward)"
                    " to parent_link in meters")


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


def source_files(camera, directory):
    paths = {}
    for kind in ("intrinsics", "extrinsics"):
        candidates = [directory / f"{camera}_{kind}.json"]
        if camera != "head":
            candidates.append(directory / f"wrist_{kind}.json")
        available = [path for path in candidates if path.is_file()]
        if len(available) != 1:
            raise ValueError(f"expected one {camera} {kind} in {directory}: {', '.join(p.name for p in candidates)}")
        paths[kind] = available[0]
    return paths


def add_config_arguments(parser):
    parser.add_argument("--head-config", type=Path, default=HEAD_CONFIG)
    parser.add_argument("--left-config", type=Path, default=LEFT_CONFIG)
    parser.add_argument("--right-config", type=Path, default=WRIST_CONFIG)


def _legacy_sources(manifest):
    """Load older Cap-X bundles with inline geometry and relative result files."""
    document = common.read_json(manifest)
    if document.get("schema_version") != 1:
        raise ValueError("unsupported calibration bundle schema")
    entries = document["cameras"]
    if all("source_files" in entries[name] and "source_sha256" in entries[name] for name in CAMERAS):
        return None
    if any("source_files" in entries[name] or "source_sha256" in entries[name] for name in CAMERAS):
        raise ValueError("some camera results lack source hashes")
    if document.get("frame_convention") != FRAME_CONVENTION:
        raise ValueError("legacy bundle uses an unexpected camera frame convention")
    sources = {}
    for name in CAMERAS:
        entry = entries[name]
        paths = {kind: manifest.parent / entry[f"{kind}_file"] for kind in ("intrinsics", "extrinsics")}
        intrinsic, extrinsic = (common.read_json(paths[kind]) for kind in ("intrinsics", "extrinsics"))
        transform = "T_pitch_camera" if name == "head" else "T_wrist_roll_camera"
        if (entry["metrics"].get("passed") is not True or
                any(entry[key] != intrinsic[key] for key in ("camera_matrix", "distortion", "image_size")) or
                entry["T_parent_camera_cv"] != extrinsic[transform] or
                entry.get("joint_compensation") != extrinsic.get("joint_compensation")):
            raise ValueError(f"legacy bundle and {name} result files disagree")
        sources[name] = paths
    return sources


def load_calibrations(manifest, head_config, left_config, right_config, *, files=None):
    if manifest is not None:
        legacy = _legacy_sources(manifest)
        if legacy is not None:
            files, manifest = legacy, None
    by_side = {}
    for side, config in (("left", left_config), ("right", right_config)):
        camera = f"{side}_wrist"
        sources = {"head": files["head"], "wrist": files[camera]} if files else None
        calibration = Calibration(manifest, config, head_config=head_config, files=sources)
        if calibration.side != side:
            raise ValueError(f"--{side}-config must describe the {side} wrist")
        by_side[side] = calibration
    left, right = by_side["left"], by_side["right"]
    if left.config["robot"]["base_link"] != right.config["robot"]["base_link"]:
        raise ValueError("all three camera calibrations must use the same base frame")
    return by_side


def _entry(camera, files, calibration):
    intr = common.read_json(files["intrinsics"])
    ext = common.read_json(files["extrinsics"])
    head = camera == "head"
    if head and ext.get("joint_compensation") is not None:
        raise ValueError("head results cannot contain wrist joint compensation")
    mount = calibration.head_mount if head else calibration.wrist_mount
    parent = (calibration.head_config["robot"]["pitch_link"] if head
              else calibration.config["robot"]["mount_link"])
    k = calibration.k if head else calibration.wrist_k
    models = {kind: path.name for kind, path in files.items()}
    result = {
        "intrinsics_file": models["intrinsics"], "extrinsics_file": models["extrinsics"],
        "source_files": models, "source_sha256": {kind: sha256(path) for kind, path in files.items()},
        "parent_link": parent, "camera_matrix": intr["camera_matrix"], "image_size": intr["image_size"],
        "distortion": intr["distortion"], "T_parent_camera_cv": mount,
        "joint_compensation": ext.get("joint_compensation"),
        "capx_rig_equivalent": to_capx_rig_pose(mount, k, intr["image_size"]),
        "metrics": {"intrinsics_rms_px": intr["rms_px"], "passed": True},
    }
    if ext.get("intrinsics_sha256"):
        result["intrinsics_sha256_for_extrinsics"] = ext["intrinsics_sha256"]
    for group in ("training", "holdout"):
        residuals = ext.get(group)
        if isinstance(residuals, list) and residuals:
            result["metrics"][f"max_{group}_mm"] = max(row["translation_m"] for row in residuals) * 1000
    return result


def export_bundle(args):
    output = args.output_dir.expanduser().resolve()
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise ValueError("bundle output must be a new or empty directory")
    accid = args.robot_accid.strip()
    if not accid:
        raise ValueError("--robot-accid must be nonempty")
    output.parent.mkdir(parents=True, exist_ok=True)
    sessions = dict(zip(CAMERAS, (args.head_session, args.left_session, args.right_session)))
    with tempfile.TemporaryDirectory(prefix=".bundle-", dir=output.parent) as temporary:
        staged = Path(temporary) / "bundle"
        staged.mkdir()
        files = {}
        for name, session in sessions.items():
            files[name] = {}
            for kind, source in source_files(name, session).items():
                target = staged / f"{name}_{kind}.json"
                shutil.copyfile(source, target)
                files[name][kind] = target
        calibrations = load_calibrations(None, args.head_config, args.left_config, args.right_config, files=files)
        entries = {camera: _entry(camera, files[camera], calibrations[
            "right" if camera == "right_wrist" else "left"]) for camera in CAMERAS}
        common.write_json(staged / "calibration_bundle.json", {
            "schema_version": 1, "frame_convention": FRAME_CONVENTION, "robot_accid": accid,
            "exported_at": datetime.now(timezone.utc).isoformat(timespec="seconds"), "cameras": entries,
        })
        staged.replace(output)
    return output / "calibration_bundle.json"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_config_arguments(parser)
    for name in ("head", "left", "right"):
        parser.add_argument(f"--{name}-session", required=True, type=Path)
    parser.add_argument("--robot-accid", required=True)
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        print(export_bundle(args))
    except (OSError, ValueError, KeyError) as error:
        print(f"Bundle unavailable: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
