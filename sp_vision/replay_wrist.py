#!/usr/bin/env python3
"""Inspect taught wrist poses, or capture fresh samples during a planned or taught replay."""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import os
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")
os.environ.setdefault("OPENCV_OPENCL_RUNTIME", "disabled")

import cv2
import numpy as np

if __package__:
    from . import calibration as common, calibration_wrist as wrist
else:
    import calibration as common
    import calibration_wrist as wrist


def selection(spec, available):
    if spec is None:
        return sorted(available)
    ids = set()
    for part in spec.split(","):
        if not re.fullmatch(r"[0-9]+(?:-[0-9]+)?", part):
            raise ValueError("use --views 1-10,12,14-20")
        ends = [int(v) for v in part.split("-")]
        if not 1 <= ends[0] <= ends[-1] <= max(available):
            raise ValueError(f"invalid view range {part}")
        ids.update(range(ends[0], ends[-1] + 1))
    missing = ids.difference(available)
    if missing:
        raise ValueError(f"missing source views: {sorted(missing)}")
    return sorted(ids)


def load_stops(cfg, source, views):
    side = wrist.camera_side(cfg)
    names = cfg["robot"]["arm_joint_names"][side]
    joints = ET.parse(common.config_path(cfg, cfg["robot"]["urdf"])).getroot()
    limits = []
    for name in names:
        joint = joints.find(f"joint[@name='{name}']")
        if joint is None:
            raise ValueError(f"unknown URDF joint {name}")
        if joint.get("type") == "continuous":
            limits.append((-np.inf, np.inf))
        else:
            limit = joint.find("limit")
            limits.append((float(limit.attrib["lower"]), float(limit.attrib["upper"])))
    low, high = np.asarray(limits).T
    paths = {}
    for path in source.glob("view-*"):
        if re.fullmatch(r"view-[0-9]+", path.name):
            index = int(path.name[5:])
            if index in paths:
                raise ValueError(f"duplicate source view number {index}")
            paths[index] = path
    if not paths:
        raise ValueError(f"no source views in {source}")
    stops = []
    for index in selection(views, paths):
        path = paths[index]
        frame = common.read_json(path / "frame.json")
        if frame.get("detection", {}).get("accepted") is not True:
            raise ValueError(f"{path.name} is not an accepted capture")
        if not (path / "color.png").is_file():
            raise ValueError(f"{path.name} lacks color.png")
        q = np.asarray(wrist.check_frame(cfg, frame), dtype=float)
        if q.shape != (14,) or np.asarray(frame["arm_q14"]).shape != (14,):
            raise ValueError(f"{path.name}: expected 14 named arm joints")
        angles = q[:7] if side == "left" else q[7:]
        bad = [name for name, exceeded in zip(names, (angles < low) | (angles > high)) if exceeded]
        stops.append((path.name, angles, bad))
    return stops


def ordered_corners(image, cfg):
    corners, quality = common.detect_board(image, cfg)
    if not quality["accepted"]:
        return None, quality, False
    if common.marker_board.is_marker_board(cfg["board"]):
        return corners, quality, False
    rows, cols = cfg["board"]["rows"], cfg["board"]["columns"]
    if (rows + cols) % 2 == 0:
        raise ValueError("this automatic corner ordering requires opposite parity of the row and column counts")
    grid = corners.reshape(rows, cols, 2)
    centers = (grid[1:, 1:] + grid[:-1, 1:] + grid[1:, :-1] + grid[:-1, :-1]) / 4
    x, y = np.rint(centers).astype(int).transpose(2, 0, 1)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    values = gray[y, x]
    parity = np.indices(values.shape).sum(axis=0) % 2
    contrast = float(np.median(values[parity == 0])) - float(np.median(values[parity == 1]))
    if abs(contrast) < 20:
        return None, {**quality, "accepted": False, "reason": "ambiguous checkerboard polarity"}, False
    # The first interior cell is physically dark at every pose, including after a 180° turn.
    flip = contrast > 0
    return (corners[::-1].copy() if flip else corners), {**quality, "flip_180": flip}, flip


def capture_stop(cfg, output, stop, tolerance, timeout):
    name, target, _ = stop
    deadline = time.monotonic() + timeout
    reason = "waiting for a stationary image"
    while time.monotonic() < deadline:
        try:
            image, sample = wrist.capture_pair(cfg, stationary=True)
        except (RuntimeError, subprocess.TimeoutExpired) as exc:
            reason = str(exc)
            print(f"{name}: {reason}", flush=True)
            continue
        q = wrist.arm_state(cfg, sample["joints"])
        angles = q[:7] if wrist.camera_side(cfg) == "left" else q[7:]
        error = np.degrees(np.max(np.abs(target - angles)))
        if error > tolerance:
            reason = f"maximum joint error {error:.2f} degrees"
            continue
        corners, quality, flip = ordered_corners(image, cfg)
        if corners is None:
            reason = str(quality)
            continue
        frame = dict(schema_version=1, camera_id=wrist.camera_side(cfg) + "_wrist_color",
                     camera_frame_id=sample["frame_id"], timestamp_s=sample["image_stamp_ns"]/1e9,
                     arm_q14=q, sensor_sync=sample, pattern=common.board_pattern(cfg),
                     detection=quality, corner_order_reversed_180=flip, source_view=name)
        wrist.check_frame(cfg, frame)
        with tempfile.TemporaryDirectory(prefix=".capture-", dir=output) as temp:
            stage = Path(temp) / name
            stage.mkdir()
            overlay = common.draw_detection(image, corners, cfg, quality)
            for filename, data in (("color.png", image), ("corners.png", overlay)):
                if not cv2.imwrite(str(stage / filename), data):
                    raise OSError(f"failed to write {filename}")
            common.write_json(stage / "frame.json", frame)
            stage.rename(output / name)
        print(f"{name} 采集完成  {len(corners)} corners, max joint error {error:.2f} degrees", flush=True)
        return
    raise RuntimeError(f"{name} not captured: {reason}")


@contextmanager
def output_session(args, cfg, stops):
    source, out = args.source.resolve(), args.output.resolve()
    if source == out or source in out.parents or out in source.parents:
        raise ValueError("choose a separate output session beside the source")
    out.mkdir(parents=True, exist_ok=True)
    with (out / ".replay.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        cfg_hash = hashlib.sha256(args.config.read_bytes()).hexdigest()
        recipe = dict(version=1, source=str(source), config_sha256=cfg_hash,
                      tolerance_deg=args.tolerance_deg,
                      stops=[[name, q.tolist()] for name, q, _ in stops])
        if (common.marker_board.is_marker_board(cfg.get("board", {}))
                or getattr(args, "pattern", None) is not None
                or getattr(args, "square_m", None) is not None):
            recipe["pattern"] = common.board_pattern(cfg)
        manifest = out / "replay.json"
        if manifest.exists():
            if not args.resume or common.read_json(manifest) != recipe:
                raise ValueError("existing output requires --resume and identical source poses/settings")
        else:
            if args.resume or any(p.name != ".replay.lock" for p in out.iterdir()):
                raise ValueError("use a new empty directory for a new session")
            common.write_json(manifest, recipe)
        saved = {p.name for p in out.glob("view-*")}
        expected = [s[0] for s in stops]
        if saved != set(expected[:len(saved)]):
            raise ValueError("saved views do not form a prefix of this replay")
        for name in expected[:len(saved)]:
            frame = common.read_json(out / name / "frame.json")
            wrist.check_frame(cfg, frame)
            if (frame.get("source_view") != name or frame["detection"]["accepted"] is not True
                    or not all((out / name / f).is_file() for f in ("color.png", "corners.png"))):
                raise ValueError(f"incomplete saved view {name}")
        yield out, stops[len(saved):]


def moveit_request(args, names, angles):
    backend = Path(__file__).with_name("tron2_replay_moveit.py")
    options = ["--group", args.group, "--table-object", args.table_object,
               "--physical-base-frame", args.physical_base_frame, "--joint-names",
               *names, "--positions", *(format(value, ".15f") for value in angles), "--execute" if args.execute else "--plan-only"]
    if args.planner_host:
        host = args.planner_host
        if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@-]*", host):
            raise ValueError("invalid planner SSH host")
        cmd = "source " + shlex.quote(args.planner_setup) + " && exec " + shlex.join(["python3", "-", *options])
        proc = subprocess.run(["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                               host, "bash -lc " + shlex.quote(cmd)], input=backend.read_bytes())
    else:
        proc = subprocess.run([sys.executable, str(backend), *options])
    if proc.returncode:
        detail = "; inspect the controller before resuming" if args.execute else ""
        raise RuntimeError(f"planner stopped (exit {proc.returncode}){detail}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["inspect", "watch", "moveit"])
    parser.add_argument("--source", type=Path, default=Path("data/left_wrist"))
    parser.add_argument("--config", type=Path, default=Path("configs/wrist_left_config.json"))
    parser.add_argument("--views", help="source IDs in numerical order, e.g. 1-10,12,14-20")
    parser.add_argument("--export", type=Path, help="write the inspected pose list to a new JSON file")
    parser.add_argument("--in-limits-only", action="store_true", help="explicitly omit targets outside the configured URDF")
    parser.add_argument("--output", type=Path, help="new capture session (required for watch and execution)")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--timeout", type=float, default=120, help="seconds waiting for each stationary accepted image")
    parser.add_argument("--tolerance-deg", type=float, default=1.0)
    parser.add_argument("--group", help="existing seven-joint MoveIt planning group for this wrist")
    parser.add_argument("--table-object", help="collision object ID of the actual table in the planning scene")
    parser.add_argument("--physical-base-frame", help="commissioned Z-up physical-base frame of the table collision object")
    parser.add_argument("--planner-host", help="optional SSH destination of a commissioned MoveIt machine")
    parser.add_argument("--planner-setup", default="/opt/ros/foxy/setup.bash", help="remote ROS/workspace setup.bash")
    parser.add_argument("--execute", action="store_true", help="execute each collision-planned path and capture after arrival")
    common.add_board_arguments(parser)
    args = parser.parse_args()
    if not np.isfinite(args.timeout) or args.timeout <= 0 or not 0 < args.tolerance_deg <= 3:
        parser.error("require a positive finite timeout and joint tolerance in (0, 3] degrees")
    if args.mode != "moveit" and args.execute:
        parser.error("--execute is only valid with moveit")
    if args.export and args.mode != "inspect":
        parser.error("--export is only valid with inspect")
    if args.mode == "moveit" and not (args.group and args.table_object and args.physical_base_frame):
        parser.error("moveit requires --group, --table-object and --physical-base-frame of the commissioned planning scene")
    cv2.ocl.setUseOpenCL(False)
    cfg = wrist.load_config(args.config)
    common.apply_board_arguments(cfg, args)
    side = wrist.camera_side(cfg)
    stops = load_stops(cfg, args.source, args.views)
    rejected = [name for name, _, bad in stops if bad]
    if args.mode == "inspect":
        if args.in_limits_only:
            print("Omitting outside-URDF views:", ", ".join(rejected) or "none")
            stops = [stop for stop in stops if not stop[2]]
        if args.export:
            payload = dict(schema_version=1, side=side, units="rad",
                           joint_names=cfg["robot"]["arm_joint_names"][side],
                           poses=[dict(view=name, positions=q.tolist(), outside_urdf=bad)
                                  for name, q, bad in stops])
            with args.export.open("x", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2, allow_nan=False)
                handle.write("\n")
        prev = None
        print(f"{side} wrist, {len(stops)} accepted source views; angles are in radians")
        for name, q, bad in stops:
            step = "-" if prev is None else f"{np.degrees(max(abs(q-prev))):.2f}"
            print(f"{name}: {np.round(q, 5).tolist()}  max delta deg={step}" +
                  (f"  outside URDF: {', '.join(bad)}" if bad else ""))
            prev = q
        print(f"Outside URDF ({len(rejected)}): {', '.join(rejected) or 'none'}")
        return
    if args.in_limits_only:
        print("Omitting outside-URDF views:", ", ".join(rejected) or "none", flush=True)
        stops = [stop for stop in stops if not stop[2]]
    elif rejected and args.mode == "moveit":
        parser.error("outside URDF: " + ", ".join(rejected) + "; select --views or use --in-limits-only")
    if not stops:
        parser.error("empty pose selection")
    names = cfg["robot"]["arm_joint_names"][side]
    if args.mode == "moveit" and not args.execute:
        # Each individual plan starts from the live state. No virtual chaining of trajectories.
        for name, q, _ in stops:
            print(f"Planning from the current state to {name}", flush=True)
            moveit_request(args, names, q)
        return
    if not args.output:
        parser.error("a new --output session is required")
    with output_session(args, cfg, stops) as (out, remaining):
        for stop in remaining:
            print(f"Waiting for {stop[0]} ({side} wrist)", flush=True)
            if args.mode == "moveit":
                moveit_request(args, names, stop[1])
            capture_stop(cfg, out, stop, args.tolerance_deg, args.timeout)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError) as exc:
        sys.exit(f"error: {exc}")
