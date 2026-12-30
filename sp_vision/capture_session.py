"""Interactive calibration capture and crash-safe storage for numbered views."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
import errno
import fcntl
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from threading import Thread
import time

os.environ.setdefault("OPENCV_OPENCL_RUNTIME", "disabled")
import cv2
import numpy as np

if __package__:
    from . import calibration as common
else:
    import calibration as common


_AUTO_DELAY_S = 0.5
_FRESH_S = 0.4


def _sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            os.fsync(fd)
        except OSError as error:
            if error.errno not in (errno.EINVAL, errno.ENOTSUP):
                raise
    finally:
        os.close(fd)


def _archive_directory(path, label):
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return Path(tempfile.mkdtemp(prefix=f"{path.name}.{label}-{timestamp}-", dir=path.parent))


class CaptureSession:
    """Commit complete views as they are saved and retain replaced or undone data."""

    def __init__(self, config, session, *, append=False):
        self.config = config
        self.path = Path(session)
        self.append = append
        self.existing = []
        self.saved = []
        self._active = False
        self._image_size = None
        self._lock = None

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = self.path.with_name(f".{self.path.name}.capture.lock").open("a")
        try:
            try:
                fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError(f"Another capture is using {self.path}") from error
            if self.path.is_symlink() or (self.path.exists() and not self.path.is_dir()):
                raise ValueError(f"Capture session must be a directory: {self.path}")
            if self.append:
                self.existing = common.enumerate_views(self.path)
                for view in self.existing:
                    frame_path = view / "frame.json"
                    frame = common.read_json(frame_path)
                    common.check_board_pattern(self.config, frame.get("pattern"), str(frame_path))
                    robot = self.config.get("robot", {})
                    if "mount_link" in robot:
                        if __package__:
                            from .calibration_wrist import check_frame
                        else:
                            from calibration_wrist import check_frame
                        check_frame(self.config, frame)
                    elif "head_joint_names" in robot:
                        common.check_frame_sync(frame, self.config)
                    has_size = "width" in frame and "height" in frame
                    if has_size:
                        size = (frame["width"], frame["height"])
                        self._check_image_size(size)
                        self._image_size = size
                    if view == self.existing[-1] or not has_size:
                        image = cv2.imread(str(view / "color.png"), cv2.IMREAD_COLOR)
                        if image is None:
                            raise ValueError(f"Cannot read {view / 'color.png'}")
                        size = image.shape[1], image.shape[0]
                        self._check_image_size(size)
                        self._image_size = size
                self._active = self.path.is_dir()
            numbered = [int(view.name[5:]) for view in self.path.glob("view-*")
                        if re.fullmatch(r"view-\d+", view.name)] if self._active else []
            self._next_index = max(numbered, default=0) + 1
        except BaseException:
            self._lock.close()
            raise
        return self

    def __exit__(self, *_):
        self._lock.close()

    def _check_image_size(self, size):
        if self._image_size is not None and size != self._image_size:
            raise ValueError(f"Capture image size {size} differs from the session size {self._image_size}")

    def save(self, image, frame, drawing):
        size = (image.shape[1], image.shape[0])
        self._check_image_size(size)
        parent = self.path if self._active else self.path.parent
        destination = self.path / f"view-{self._next_index:03d}"
        with tempfile.TemporaryDirectory(prefix=f".{self.path.name}-capture-", dir=parent) as staging:
            prepared = Path(staging) / "session"
            view = prepared / destination.name
            view.mkdir(parents=True)
            for name, pixels in (("color.png", image), ("corners.png", drawing)):
                if not cv2.imwrite(str(view / name), pixels):
                    raise OSError(f"Cannot write {view / name}")
            common.write_json(view / "frame.json", frame)
            for path in view.iterdir():
                with path.open("rb") as handle:
                    os.fsync(handle.fileno())
            _sync_directory(view)
            if self._active:
                if destination.exists():
                    raise FileExistsError(destination)
                view.rename(destination)
            else:
                _sync_directory(prepared)
                self._activate(prepared)
        _sync_directory(self.path)
        self.saved.append(destination)
        self._image_size = size
        self._next_index += 1
        return destination

    def _activate(self, prepared):
        archive = None
        if self.path.exists():
            if self.append:
                raise FileExistsError(f"Session appeared during capture: {self.path}")
            archive = _archive_directory(self.path, "backup")
            self.path.replace(archive)
        try:
            if archive is not None:
                _sync_directory(self.path.parent)
            prepared.rename(self.path)
        except OSError:
            if archive is not None:
                archive.rename(self.path)
                _sync_directory(self.path.parent)
            raise
        _sync_directory(self.path.parent)
        self._active = True
        if archive is not None:
            print(f"Previous capture session retained at {archive}", flush=True)

    def undo(self):
        if not self.saved:
            return None
        view = self.saved[-1]
        archive = Path(tempfile.mkdtemp(prefix=".capture-undo-", dir=self.path))
        retained = view.rename(archive / view.name)
        _sync_directory(archive)
        _sync_directory(self.path)
        self.saved.pop()
        self._next_index -= 1
        return retained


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
    points = common.matched_board_points(config, observation.metrics)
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
    if common.marker_board.is_marker_board(config["board"]) or "charuco_ids" in observation.metrics:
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
    frame.update(width=image.shape[1], height=image.shape[0], pattern=common.board_pattern(config),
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
    if common.marker_board.is_marker_board(config["board"]) or "charuco_ids" in view.metrics:
        view.frame["corner_order_source"] = "board_ids"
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


def _excitation(config, history):
    if __package__:
        from .calibration_wrist import wrist_rotation_excitation
    else:
        from calibration_wrist import wrist_rotation_excitation
    span, axis2 = wrist_rotation_excitation([item.pose[:3, :3] for item in history])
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
    sound = Path("/System/Library/Sounds/Pop.aiff")
    if sys.platform == "darwin" and sound.is_file():
        try:
            player = subprocess.Popen(["/usr/bin/afplay", str(sound)], stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL)
            Thread(target=player.wait, daemon=True).start()
            return
        except OSError:
            pass
    print("\a", end="", flush=True)


def _render(config, view, history, saved, total, count, holdout, status):
    if view is None:
        drawing = np.zeros((480, 640, 3), dtype=np.uint8)
        accepted = False
    else:
        drawing = common.draw_detection(view.image, view.corners, config, view.metrics, show_summary=False)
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
    summary = common.detection_summary(config, view.metrics) if view is not None else ""
    lines = [progress, _excitation(config, history), status, summary]
    if holdout and saved >= count - holdout:
        lines.append("Holdout views now. Vary tilt, distance and image position.")
    elif holdout:
        lines.append(f"Last {holdout} views are reserved for holdout validation.")
    flip = "f reverse corner order   " if not common.marker_board.is_marker_board(config["board"]) else ""
    lines.append(f"s save   {flip}r recapture   u undo   q quit")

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


@contextmanager
def _capture_storage(config, session, count, append, auto):
    """Optionally wait for a full automatic run before replacing numbered views."""
    with CaptureSession(config, session, append=append) as current:
        if append or not auto or not config.get("capture", {}).get("replace_on_complete"):
            yield current
            return
        path = current.path
        with tempfile.TemporaryDirectory(dir=path.parent, prefix=f".{path.name}-pending-") as tmp:
            with CaptureSession(config, Path(tmp) / "new") as staged:
                yield staged
                if len(staged.saved) != count:
                    print("Incomplete capture. Previous views kept, staged views discarded.")
                    return
                path.mkdir(exist_ok=True)
                previous = [v for v in path.iterdir() if v.is_dir() and re.fullmatch(r"view-\d+", v.name)]
                backup = _archive_directory(path, "backup") if previous else None
                installed = []
                try:
                    for view in previous:
                        view.rename(backup / view.name)
                    for view in staged.saved:
                        target = path / view.name
                        if target.exists():
                            raise FileExistsError(target)
                        installed.append(view.rename(target))
                    _sync_directory(path)
                except OSError:
                    for view in installed:
                        view.rename(staged.path / view.name)
                    if backup:
                        for view in backup.iterdir():
                            view.rename(path / view.name)
                    raise
                if backup:
                    print(f"Previous views retained at {backup}", flush=True)


def run_capture(config, session, count, append, auto, stream, build_frame, nominal_pose, *, intrinsics=None):
    """Update the live preview and commit an accepted manual or automatic sample."""
    if count < 1:
        raise ValueError("--count must be positive")
    configured = config.get("capture", {}).get("preview_intrinsics")
    if intrinsics is None and configured:
        intrinsics = common.config_path(config, configured)
    if isinstance(intrinsics, (str, Path)):
        intrinsics = common.read_json(intrinsics)
    holdout = int(config.get("quality", {}).get("holdout_count", 6))
    can_flip = not common.marker_board.is_marker_board(config["board"])
    window = "TRON2 calibration capture"
    print("Keys: s=save, r/space=recapture, u/Backspace=undo, q=quit"
          + (", f=flip checkerboard order" if can_flip else ""), flush=True)
    with _capture_storage(config, session, count, append, auto) as storage:
        history = _load_history(config, storage.existing, nominal_pose, intrinsics)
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
                auto_ok = auto and flip is None and stationary and diverse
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
                elif not auto:
                    status = "Board ready. Press s to save."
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
                if key == ord("f") and can_flip and usable and raw.corners is not None:
                    flip = not view.frame["corner_order_reversed_180"]
                    view = _preview(config, raw, intrinsics, reference, flip)
                    good_since = last_good = None
                    continue
                if key in (ord("u"), 8, 127):
                    retained = storage.undo()
                    if retained is not None:
                        history.pop()
                        print(f"Undone view retained at {retained}", flush=True)
                    key = ord("r")
                recapture = key in (ord("r"), 32, 13)
                save = accepted and not recapture and (
                    key == ord("s") or (new_view and elapsed >= _AUTO_DELAY_S)
                )
                if save:
                    height, width = view.image.shape[:2]
                    path = storage.save(view.image, view.frame, drawing[:height, :width])
                    history.append(_saved_pose(view))
                    print(f"Saved {path} ({len(storage.saved)}/{count})", flush=True)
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
        return len(storage.saved)
