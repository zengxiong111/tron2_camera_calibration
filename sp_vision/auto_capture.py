"""Opt-in checkerboard capture for stationary poses on a read-only ROS 2 stream."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
import math
from pathlib import Path
import tempfile
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from . import calibration as common, calibration_wrist as wrist
    from .adapters.auto_stream import SshCaptureStream
else:
    import calibration as common
    import calibration_wrist as wrist
    from adapters.auto_stream import SshCaptureStream


_AUTO_DELAY_S = 0.5
_FRESH_S = 0.4


def _stream(config, names, profile=None):
    settings = config["capture"]
    profile = profile or {}
    key = settings.get("ssh_identity_file")
    limit = min(float(section.get("max_state_skew_ms", 100))
                for section in (settings, profile, config.get("quality", {})))
    return SshCaptureStream(
        settings.get("host", "guest@10.192.1.4"),
        settings.get("color_topic") or profile["color_topic"],
        joint_topic=settings.get("joint_topic") or profile.get("joint_state_topic", "/joint_states"),
        joint_names=names, ros_setup=settings.get("ros_setup", "/opt/ros/foxy/setup.bash"),
        ros_domain_id=int(settings.get("ros_domain_id", 0)),
        timeout_s=float(settings.get("timeout_s", 8)), max_skew_ms=limit,
        identity_file=common.config_path(config, key) if key else None,
    )


def capture_head(config, session, count, append):
    settings = config["capture"]
    names = settings.get("head_joint_names", config["robot"]["head_joint_names"])
    if len(names) != 2 or len(set(names)) != 2:
        raise ValueError("capture.head_joint_names must specify pitch and yaw in order")
    profile = common.read_json(common.config_path(config, settings["profile"]))["camera"]
    model = common.robot_kinematics(config)
    nominal = common.nominal_camera_matrix(config, model)

    def build_frame(image, sample):
        topic = settings.get("color_topic") or profile["color_topic"]
        if topic == "/camera/top/color/image_raw/compressed" and sample["frame_id"] != "top_color_optical_frame":
            raise ValueError("unexpected head camera frame ID")
        q = [sample["joints"][name] for name in names]
        image_ns, joint_ns = sample["image_stamp_ns"], sample["joint_stamp_ns"]
        sync = {
            "transport": "ros2_ssh", "color_timestamp_ms": image_ns / 1e6, "joint_timestamp_ms": joint_ns / 1e6,
            "state_skew_ms": abs(image_ns - joint_ns) / 1e6, "head_pitch_yaw": q,
            "state_alignment": "nearest_header_timestamp",
            "color_topic": topic,
            "joint_state_topic": settings.get("joint_topic") or profile.get("joint_state_topic", "/joint_states"),
        }
        frame = {"camera_id": "head_color_ros2", "camera_frame_id": sample["frame_id"],
                 "head_q2": q, "sensor_sync": sync}
        common.check_frame_sync(frame, config)
        return frame

    def pose(frame):
        return common.head_matrix(config, model, frame["head_q2"]) @ nominal

    return run_capture(config, session, count, append, _stream(config, names, profile), build_frame, pose)


def capture_wrist(config, session, count, append):
    side = wrist.camera_side(config)
    names = config["robot"]["ros2_joint_names"][side]
    model = common.robot_kinematics(config)
    nominal = wrist.nominal_matrix(config, model)

    def build_frame(image, sample):
        frame = {
            "camera_id": f"{side}_wrist_color", "camera_frame_id": sample["frame_id"],
            "arm_q14": wrist.arm_state(config, sample["joints"]),
            "sensor_sync": {k: v for k, v in sample.items() if k != "received_monotonic"},
        }
        wrist.check_frame(config, frame)
        return frame

    def pose(frame):
        return wrist.mount_matrix(config, model, frame["arm_q14"]) @ nominal

    return run_capture(config, session, count, append, _stream(config, names), build_frame, pose)


class _Storage:
    """Stage replacements like manual capture. Append complete views individually."""

    def __init__(self, destination, temporary, existing):
        self.destination = destination
        self.temporary = temporary
        self.existing = existing
        self.saved = []
        self.shape = None
        if existing:
            previous = cv2.imread(str(existing[-1] / "color.png"), cv2.IMREAD_COLOR)
            if previous is None:
                raise ValueError(f"cannot read the last saved view in {destination}")
            self.shape = previous.shape
        self.first = max((int(path.name[5:]) for path in existing), default=0) + 1

    def save(self, image, frame, drawing):
        if self.shape is not None and image.shape != self.shape:
            raise ValueError("image size differs from the current session")
        path = self.destination / f"view-{self.first + len(self.saved):03d}"
        if path.exists():
            raise FileExistsError(path)
        view = Path(tempfile.mkdtemp(dir=self.temporary))
        for name, pixels in (("color.png", image), ("corners.png", drawing)):
            if not cv2.imwrite(str(view / name), pixels):
                raise OSError(f"cannot write {path / name}")
        common.write_json(view / "frame.json", frame)
        view.rename(path)
        self.shape = image.shape
        self.saved.append(path)
        return path

    def undo(self):
        if self.saved:
            path = self.saved[-1]
            path.rename(Path(tempfile.mkdtemp(dir=self.temporary)) / path.name)
            return self.saved.pop()


@contextmanager
def _views(config, session, append):
    session.mkdir(parents=True, exist_ok=True)
    existing = common.enumerate_views(session) if append else []
    for path in existing:
        frame = common.read_json(path / "frame.json")
        common.check_intrinsics_pattern(config, frame)
        if "mount_link" in config["robot"]:
            wrist.check_frame(config, frame)
        else:
            common.check_frame_sync(frame, config)
    with tempfile.TemporaryDirectory(prefix=f".{session.name}-capture-", dir=session.parent) as tmp:
        destination = session if append else Path(tmp) / "new"
        destination.mkdir(exist_ok=True)
        yield _Storage(destination, Path(tmp), existing)


@dataclass
class _Observation:
    image: np.ndarray
    frame: dict
    corners: np.ndarray | None
    pose: np.ndarray | None
    stationary: bool
    acquired: float
    board_x: np.ndarray | None = None

    @property
    def metrics(self):
        return self.frame["detection"]

    @property
    def center(self):
        return self.corners.mean(axis=0) if self.corners is not None else None


@dataclass
class _SavedPose:
    pose: np.ndarray
    center: np.ndarray
    board_x: np.ndarray | None
    head_q2: list | None


def _camera_geometry(image, intrinsics):
    height, width = image.shape[:2]
    if intrinsics is None:
        focal = 0.65 * width
        return np.array([[focal, 0, (width - 1) / 2],
                         [0, focal, (height - 1) / 2], [0, 0, 1]], dtype=float), np.zeros(5)
    if tuple(intrinsics.get("image_size", (width, height))) != (width, height):
        raise ValueError("Orientation intrinsics use a different image size")
    return np.asarray(intrinsics["camera_matrix"], dtype=float), np.asarray(intrinsics["distortion"], dtype=float)


def _board_x(config, observation, intrinsics):
    camera, distortion = _camera_geometry(observation.image, intrinsics)
    points = common.board_points(config)
    relative, rms = common.solve_pnp(observation.corners, camera, distortion, points)
    limit = float(config.get("quality", {}).get("max_pnp_rms_px", 1.5))
    if intrinsics is None:
        limit = max(limit, 3.0)
    if not np.isfinite(rms) or rms > limit:
        raise ValueError(f"Board direction PnP has high residual ({rms:.2f} px)")
    direction = (observation.pose @ relative)[:3, 0]
    if not np.isfinite(direction).all() or np.linalg.norm(direction) < 0.5:
        raise ValueError("Board direction is invalid")
    return direction / np.linalg.norm(direction)


def _orient(config, observation, intrinsics, reference, override=False):
    """Resolve the 180-degree checkerboard symmetry in the robot base frame."""
    if observation.corners is None or not observation.metrics.get("accepted"):
        return
    try:
        direction = _board_x(config, observation, intrinsics)
    except (cv2.error, ValueError) as error:
        if not override:
            observation.metrics.update(accepted=False, reason=str(error))
        return
    if reference is None:
        # Use a fixed base-frame sign convention to initialize the board frame.
        axis = int(np.argmax(np.abs(direction)))
        alignment = float(direction[axis])
    else:
        alignment = float(np.dot(reference, direction))
    if not override and abs(alignment) < 0.5:
        observation.metrics.update(accepted=False, reason="Ambiguous board direction; press f to select it")
        return
    if not override and alignment < 0:
        observation.corners = observation.corners[::-1].copy()
        direction = -direction
    observation.board_x = direction


def _observe(config, image, sample, acquired, build_frame, nominal_pose):
    frame = {"schema_version": common.SCHEMA_VERSION, "timestamp_s": time.time()}
    pose = None
    corners, metrics = common.detect_board(image, config)
    try:
        frame.update(build_frame(image, sample))
        pose = np.asarray(nominal_pose(frame), dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("Nominal camera pose is invalid")
    except (KeyError, ValueError) as error:
        metrics.update(accepted=False, reason=str(error))
    frame.update(width=image.shape[1], height=image.shape[0], pattern=dict(config["board"]),
                 corner_order_reversed_180=False, detection=metrics)
    return _Observation(image, frame, corners, pose, bool(sample.get("stationary", False)), acquired)


def _preview(config, raw, intrinsics, reference, flip=None):
    frame = dict(raw.frame, detection=dict(raw.metrics))
    view = _Observation(raw.image, frame, raw.corners, raw.pose, raw.stationary, raw.acquired)
    if flip and view.corners is not None:
        view.corners = view.corners[::-1].copy()
    before = view.corners
    _orient(config, view, intrinsics, reference, override=flip is not None)
    reversed_order = bool(flip) ^ (view.corners is not before)
    view.frame["corner_order_reversed_180"] = reversed_order
    view.frame["corner_order_source"] = "manual" if flip is not None else "automatic"
    if "flip_180" in view.metrics:
        view.metrics["flip_180"] = reversed_order
    return view


def _saved_pose(view):
    return _SavedPose(view.pose, view.center, view.board_x, view.frame.get("head_q2"))


def _load_history(config, paths, nominal_pose, intrinsics):
    saved = []
    for path in paths:
        try:
            image, frame, corners, metrics = common.load_view(path, config)
            if not metrics.get("accepted"):
                continue
            frame["detection"] = metrics
            observation = _Observation(image, frame, corners, np.asarray(nominal_pose(frame)), False, 0.0)
            _orient(config, observation, intrinsics, None, override=True)
            saved.append(_saved_pose(observation))
        except (cv2.error, KeyError, ValueError, OSError) as error:
            print(f"Cannot include {path.name} in live pose guidance: {error}", flush=True)
    return saved


def _is_diverse(view, previous):
    if previous is None:
        return True
    rotation = math.degrees(common.rotation_angle(previous.pose[:3, :3].T @ view.pose[:3, :3]))
    displacement = np.linalg.norm(previous.pose[:3, 3] - view.pose[:3, 3])
    shift = np.linalg.norm(previous.center - view.center)
    return rotation >= 8 or displacement >= 0.04 or shift >= 60


def _wrist_rotation_excitation(rotations) -> tuple[float, float]:
    """Match the wrist hand-eye solver's orientation span and second axis score."""
    if len(rotations) < 2:
        return 0.0, 0.0
    vectors = Rotation.from_matrix([rotations[0].T @ rotation for rotation in rotations[1:]]).as_rotvec()
    span = math.degrees(float(np.max(np.linalg.norm(vectors, axis=1))))
    singular_values = np.linalg.svd(vectors, compute_uv=False)
    return span, float(singular_values[1]) if len(singular_values) > 1 else 0.0


def _excitation(config, history):
    span, axis2 = _wrist_rotation_excitation([item.pose[:3, :3] for item in history])
    quality = config.get("quality", {})
    head = [item.head_q2 for item in history if item.head_q2 is not None]
    if head or "head_joint_names" in config.get("robot", {}):
        pitch, yaw = np.degrees(np.ptp(head, axis=0)) if head else (0.0, 0.0)
        minimum = math.degrees(float(quality.get("min_head_span_rad", 0.20)))
        return f"Pitch {pitch:.1f}/{minimum:.1f} deg   Yaw {yaw:.1f}/{minimum:.1f} deg   Axis2 {axis2:.3f} rad"
    min_span = float(quality.get("min_mount_rotation_span_deg", 20))
    min_axis2 = float(quality.get("min_secondary_rotation_rad", 0.12))
    return f"Rot span {span:.1f}/{min_span:g} deg   Axis2 {axis2:.3f}/{min_axis2:g} rad"


def _beep():
    print("\a", end="", flush=True)


def _render(config, view, history, saved, total, count, holdout, status):
    if view is None:
        drawing = np.zeros((480, 640, 3), dtype=np.uint8)
        accepted = False
    else:
        drawing = (common.draw_detection(view.image, view.corners, config, view.metrics)
                   if view.corners is not None else view.image.copy())
        accepted = view.metrics.get("accepted", False)
        if view.corners is not None:
            hull = cv2.convexHull(np.rint(view.corners).astype(np.int32))
            cv2.polylines(drawing, [hull], True, (30, 220, 30) if accepted else (30, 30, 245), 2, cv2.LINE_AA)
    height, width = drawing.shape[:2]
    occupied_regions = set()
    for item in history:
        x, y = np.rint(item.center).astype(int)
        if 0 <= x < width and 0 <= y < height:
            occupied_regions.add((3 * x // width, 3 * y // height))
            cv2.circle(drawing, (x, y), 4, (55, 255, 80), -1, cv2.LINE_AA)
    skew = None if view is None else view.frame.get("sensor_sync", {}).get("state_skew_ms")
    skew_text = f"   Skew {float(skew):.1f} ms" if skew is not None else ""
    if view is not None:
        source = view.frame.get("corner_order_source")
        if source == "automatic" and view.frame["corner_order_reversed_180"]:
            status = "AUTO-FLIPPED CORNER ORDER   " + status
        elif source == "manual":
            status = "MANUAL CORNER ORDER   " + status
    progress = f"Saved {saved}/{count}   Total {total}   Coverage {len(occupied_regions)}/9 regions{skew_text}"
    lines = [progress, _excitation(config, history), status]
    if holdout and saved >= count - holdout:
        lines.append("Holdout views now. Vary tilt, distance and image position.")
    elif holdout:
        lines.append(f"Last {holdout} views are reserved for holdout validation.")
    lines.append("s save   f reverse corner order   r recapture   u undo   q quit")

    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = .44
    line_height = 19
    text_width = max(cv2.getTextSize(line, font, font_scale, 1)[0][0] for line in lines)
    preview = np.zeros((height + line_height * len(lines) + 4, max(width, text_width + 16), 3),
                       dtype=drawing.dtype)
    preview[:height, :width] = drawing
    for i, line in enumerate(lines):
        color = (100, 230, 100) if i == 2 and accepted else (235, 235, 235)
        cv2.putText(preview, line, (8, height + 15 + line_height * i), font, font_scale, color, 1, cv2.LINE_AA)
    return preview


def run_capture(config, session, count, append, stream, build_frame, nominal_pose):
    """Update the live preview and commit an accepted manual or automatic sample."""
    if count < 1:
        raise ValueError("--count must be positive")
    session = Path(session)
    path = config.get("capture", {}).get("preview_intrinsics")
    intrinsics = common.read_json(common.config_path(config, path)) if path else None
    print("Keys: s=save, r/space=recapture, u/Backspace=undo, f=flip checkerboard order, q=quit", flush=True)
    with _views(config, session, append) as storage:
        history = _load_history(config, storage.existing, nominal_pose, intrinsics)
        with stream:
            _capture_loop(config, count, stream, build_frame, nominal_pose, storage, history, intrinsics)
        if len(storage.saved) == count and not append:
            common._replace_capture_views(session, storage.destination)
        elif not append:
            print("Incomplete capture. Previous views kept, staged views discarded.")
        return len(storage.saved)


def _capture_loop(config, count, stream, build_frame, nominal_pose, storage, history, intrinsics):
    holdout = int(config.get("quality", {}).get("holdout_count", 6))
    window = "TRON2 calibration capture"
    worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="board-detection")
    pending = latest = raw = view = None
    flip = None
    good_since = last_good = None
    last_moving = -math.inf
    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        while len(storage.saved) < count:
            now = time.monotonic()
            sample = stream.latest() if flip is None else None
            if sample is not None:
                acquired = sample[1].get("received_monotonic", now)
                latest = (*sample, acquired)
                if not sample[1].get("stationary", False):
                    last_moving = acquired
                    good_since = last_good = None
            reference = next((item.board_x for item in history if item.board_x is not None), None)
            new_view = False
            if pending is not None and pending.done():
                detected = pending.result()
                pending = None
                if flip is None:
                    raw = detected
                    view = _preview(config, raw, intrinsics, reference)
                    new_view = True
            if pending is None and latest is not None and flip is None:
                pending = worker.submit(_observe, config, *latest, build_frame, nominal_pose)
                latest = None
            # f freezes a specific synchronized pair for explicit review only.
            usable = view is not None and (flip is not None or now - view.acquired <= _FRESH_S)
            accepted = usable and view.metrics.get("accepted", False)
            diverse = accepted and _is_diverse(view, history[-1] if history else None)
            stationary = accepted and view.stationary and view.acquired > last_moving
            auto_ok = flip is None and stationary and diverse
            if not auto_ok:
                good_since = last_good = None
            elif new_view:
                if last_good is None or view.acquired - last_good > _FRESH_S:
                    good_since = view.acquired
                last_good = view.acquired
            elapsed = last_good - good_since if good_since is not None else 0.0
            if not usable:
                status = "Waiting for a fresh image and synchronized joints"
            elif not accepted:
                status = view.metrics.get("reason", "Board outside quality limits")
            elif flip is not None:
                status = "Frozen pair. s saves it, r resumes live preview."
            elif not stationary:
                status = "Hold still for automatic capture."
            elif not diverse:
                status = "Change pose by 8 deg, 4 cm, or 60 px to capture."
            else:
                status = f"Hold still: {max(0.0, _AUTO_DELAY_S - elapsed):.1f} s"
            total = len(storage.existing) + len(storage.saved)
            drawing = _render(config, view, history, len(storage.saved), total, count, holdout, status)
            cv2.imshow(window, drawing)
            key = cv2.waitKey(15) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) == 0:
                break
            if key == ord("f") and usable and raw.corners is not None:
                flip = not view.frame["corner_order_reversed_180"]
                view = _preview(config, raw, intrinsics, reference, flip)
                good_since = last_good = None
                continue
            if key in (ord("u"), 8, 127):
                retained = storage.undo()
                if retained is not None:
                    history.pop()
                    print(f"Undid {retained.name}", flush=True)
                key = ord("r")
            recapture = key in (ord("r"), 32, 13)
            save = accepted and not recapture and (
                key == ord("s") or (new_view and elapsed >= _AUTO_DELAY_S)
            )
            if save:
                height, width = view.image.shape[:2]
                path = storage.save(view.image, view.frame, drawing[:height, :width])
                history.append(_saved_pose(view))
                print(f"Captured {path.name} ({len(storage.saved)}/{count})", flush=True)
                _beep()
            if save or recapture:
                if pending is not None:
                    pending.cancel()
                    pending = None
                raw = view = latest = flip = None
                good_since = last_good = None
    finally:
        worker.shutdown(wait=False, cancel_futures=True)
        cv2.destroyAllWindows()
