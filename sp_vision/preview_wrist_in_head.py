#!/usr/bin/env python3
"""Read-only live overlay of calibrated wrist camera center & XYZ axes in head RGB via ROS 2 SSH."""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

os.environ.setdefault("OPENCV_OPENCL_DEVICE", "disabled")

import cv2
import numpy as np
from scipy.optimize import minimize_scalar

import calibration as common
import calibration_wrist as cw


def extract_head_q2(joints: dict[str, float]) -> list[float]:
    for p_key, y_key in (
        ("head_pitch_Joint", "head_yaw_Joint"),
        ("head_pitch_joint", "head_yaw_joint"),
        ("head_pitch", "head_yaw"),
    ):
        if p_key in joints and y_key in joints:
            return [float(joints[p_key]), float(joints[y_key])]
    raise ValueError(f"Head joints not found in /joint_states: {sorted(joints.keys())}")


def fit_wrist_models(cfg: dict, session_dir: Path, model, roll_idx: int) -> dict:
    """Fit both 0-deg and shoulder-roll-compensated wrist extrinsics offline from a session."""
    intr = common.read_json(session_dir / "wrist_intrinsics.json")
    names = [p.name for p in common.enumerate_views(session_dir)]
    recs, _ = cw.pose_records(cfg, session_dir, names, intr, model)
    w = float(cfg["quality"]["rotation_weight_m_per_rad"])

    def solve_for(off_rad: float):
        A = []
        for r in recs:
            q = list(r["arm_q14"])
            q[roll_idx] += off_rad
            A.append(cw.mount_matrix(cfg, model, q))
        Y = [r["Y"] for r in recs]
        X, Z, _ = common.solve_handeye(A, Y, w)
        res = common.board_residuals(A, X, Y, Z)
        rms_mm = 1000.0 * math.sqrt(np.mean([e["translation_m"] ** 2 for e in res]))
        return rms_mm, X

    _, X0 = solve_for(0.0)
    opt = minimize_scalar(lambda x: solve_for(x)[0], bounds=(-0.25, 0.25), method="bounded")
    rms_c, Xc = solve_for(float(opt.x))
    return {
        "cfg": cfg,
        "roll_idx": roll_idx,
        "X0": X0,
        "Xc": Xc,
        "off_rad": float(opt.x),
        "rms_mm": rms_c,
    }


COMP_COLOR = (173, 241, 98)
ZERO_COLOR = (79, 196, 255)
AXES = (("X", (93, 101, 255)), ("Y", (88, 216, 126)), ("Z", (255, 163, 75)))
AXIS_MAX_PX = 44.0
PANEL = (32, 27, 23)
TEXT = (240, 237, 231)
MUTED = (181, 171, 157)
FONT = cv2.FONT_HERSHEY_SIMPLEX


@dataclass(frozen=True)
class Projection:
    xyz: np.ndarray
    uv: np.ndarray | None
    axes_px: np.ndarray | None
    status: str


def project_frame_points(T_head_wrist, K, D, image_shape):
    """Project the true optical center and get local screen directions of its axes."""
    xyz = T_head_wrist[:3, 3]
    if not np.isfinite(xyz).all():
        return Projection(xyz, None, None, "invalid pose")
    if xyz[2] <= 0:
        return Projection(xyz, None, None, "behind head")
    if xyz[2] <= 0.05:
        return Projection(xyz, None, None, "too close")

    zeros = np.zeros(3)
    points, jac = cv2.projectPoints(xyz.reshape(1, 3), zeros, zeros, K, D)
    uv = points.reshape(2)
    if not np.isfinite(uv).all():
        return Projection(xyz, None, None, "invalid projection")
    h, w = image_shape[:2]
    u, v = _pixel(uv)
    if not (0 <= u < w and 0 <= v < h):
        return Projection(xyz, uv, None, "off-screen")
    # The distortion fit is local to the calibrated field of view. Guard against
    # far off-axis rays folding back into the image under polynomial extrapolation.
    ray = cv2.undistortPoints(uv.reshape(1, 1, 2), K, D).reshape(2)
    if not np.allclose(ray, xyz[:2] / xyz[2], atol=0.01, rtol=0):
        return Projection(xyz, None, None, "off-screen")

    # Translation columns of projectPoints' Jacobian are d(pixel)/d(camera XYZ).
    # Scale all three together to keep their relative foreshortening on-screen.
    axes = 0.05 * (jac[:, 3:6] @ T_head_wrist[:3, :3]).T
    longest = np.linalg.norm(axes, axis=1).max()
    if not np.isfinite(longest):
        return Projection(xyz, uv, None, "in frame")
    if longest > AXIS_MAX_PX:
        axes *= AXIS_MAX_PX / longest
    return Projection(xyz, uv, axes, "in frame")


def _pixel(uv):
    return tuple(round(float(value)) for value in uv)


def _axes(image, pose):
    if pose.axes_px is None:
        return
    h, w = image.shape[:2]
    start = _pixel(pose.uv)
    for offset, (_, color) in zip(pose.axes_px, AXES):
        if np.linalg.norm(offset) < 4:
            continue
        end = _pixel(pose.uv + offset)
        visible, p1, p2 = cv2.clipLine((0, 0, w, h), start, end)
        if visible and p1 != p2:
            cv2.arrowedLine(image, p1, p2, (16, 16, 16), 4, cv2.LINE_AA, tipLength=0.23)
            cv2.arrowedLine(image, p1, p2, color, 2, cv2.LINE_AA, tipLength=0.23)


def _marker(image, uv, mode):
    xy = _pixel(uv)
    dark = (18, 18, 18)
    if mode == "comp":
        cv2.circle(image, xy, 6, dark, 4, cv2.LINE_AA)
        cv2.circle(image, xy, 6, COMP_COLOR, 2, cv2.LINE_AA)
        cv2.circle(image, xy, 2, COMP_COLOR, -1, cv2.LINE_AA)
    else:
        u, v = xy
        diamond = np.array([(u, v - 9), (u + 9, v), (u, v + 9), (u - 9, v)], dtype=np.int32)
        cv2.polylines(image, [diamond], True, dark, 4, cv2.LINE_AA)
        cv2.polylines(image, [diamond], True, ZERO_COLOR, 2, cv2.LINE_AA)


def _put(image, value, x, y, color=TEXT, scale=0.44):
    cv2.putText(image, value, (x, y), FONT, scale, color, 1, cv2.LINE_AA)


def _tag(image, tag, pose, color, occupied):
    h, w = image.shape[:2]
    x, y = _pixel(pose.uv)
    (tw, th), _ = cv2.getTextSize(tag, FONT, 0.46, 1)
    bw, bh = tw + 12, th + 8
    for left, top in ((x + 11, y - bh - 6), (x - bw - 11, y - bh - 6),
                      (x + 11, y + 6), (x - bw - 11, y + 6)):
        left = min(max(left, 2), w - bw - 2)
        top = min(max(top, 2), h - bh - 2)
        right, bottom = left + bw, top + bh
        if any(left < r and right > l and top < b and bottom > t for l, t, r, b in occupied):
            continue
        cv2.rectangle(image, (left, top), (right, bottom), PANEL, -1)
        cv2.rectangle(image, (left, top), (right, bottom), color, 1, cv2.LINE_AA)
        _put(image, tag, left + 6, top + th + 3, color, 0.46)
        occupied.append((left, top, right, bottom))
        break


def _pose_text(pose, enabled):
    if not enabled:
        return "hidden"
    if pose.status != "in frame":
        return pose.status
    u, v = _pixel(pose.uv)
    return f"({u}, {v})"


def _side_tag(side):
    return "L" if side == "left" else "R"


def choose_click_side(projections, click_uv, show_comp, show_zero):
    candidates = [
        (np.linalg.norm(pose.uv - click_uv), side)
        for side, modes in projections.items()
        for mode, enabled in (("comp", show_comp), ("zero", show_zero))
        if enabled and (pose := modes[mode]).status == "in frame"
    ]
    return min(candidates)[1] if candidates else None


def render_preview(image, projections, records, skew_ms, frozen, show_comp, show_zero,
                   show_axes, click_uv, click_side):
    height, width = image.shape[:2]
    shown = {"comp": show_comp, "zero": show_zero}
    panel_height = 52 + 38 * len(projections)
    out = np.full((height + panel_height, width, 3), PANEL, dtype=np.uint8)
    canvas = out[:height]
    canvas[:] = image
    active = {}
    for side, modes in projections.items():
        visible = {mode: pose for mode, pose in modes.items()
                   if shown[mode] and pose.status == "in frame"}
        if not visible:
            continue
        preferred = "comp" if "comp" in visible else "zero"
        active[side] = (visible, preferred)
        if len(visible) == 2:
            a, b = visible["comp"].uv, visible["zero"].uv
            if 12 < np.linalg.norm(a - b) <= 66:
                cv2.line(canvas, _pixel(a), _pixel(b), (185, 178, 161), 1, cv2.LINE_AA)
        if show_axes:
            _axes(canvas, visible[preferred])
        for mode, pose in visible.items():
            _marker(canvas, pose.uv, mode)

    occupied = []
    for visible, _ in active.values():
        for pose in visible.values():
            u, v = _pixel(pose.uv)
            occupied.append((u - 10, v - 10, u + 10, v + 10))
    for side, (visible, preferred) in active.items():
        color = COMP_COLOR if preferred == "comp" else ZERO_COLOR
        _tag(canvas, _side_tag(side), visible[preferred], color, occupied)

    if click_uv is not None:
        cv2.drawMarker(canvas, click_uv, (18, 18, 18), cv2.MARKER_CROSS, 14, 4, cv2.LINE_AA)
        cv2.drawMarker(canvas, click_uv, (255, 255, 255), cv2.MARKER_CROSS, 14, 1, cv2.LINE_AA)

    cv2.line(out, (0, height), (width - 1, height), (77, 61, 48), 1)
    y = height + 21
    _put(out, "FROZEN" if frozen else "LIVE", 12, y, ZERO_COLOR if frozen else COMP_COLOR)
    _put(out, f"RGB / joints {skew_ms:.1f} ms", 85, y)
    _put(out, "UV (px)", width // 2, y, MUTED)
    if show_axes:
        _put(out, "Optical axes", width - 163, y, MUTED)
        for index, (axis, color) in enumerate(AXES):
            _put(out, axis, width - 69 + index * 24, y, color)

    for index, (side, modes) in enumerate(projections.items()):
        line = height + 44 + 38 * index
        rec = records[side]
        _put(out, f"{_side_tag(side)}  {rec['comp']['offset_deg']:+.1f} deg", 12, line)
        _put(out, f"Comp  {_pose_text(modes['comp'], show_comp)}", width // 4, line, COMP_COLOR)
        _put(out, f"0 deg  {_pose_text(modes['zero'], show_zero)}", width // 2, line, ZERO_COLOR)
        base_key = "zero_deg" if show_zero and not show_comp else "comp"
        xyz = rec[base_key]["base_xyz_m"]
        base_xyz = tuple(round(value * 1000) for value in xyz) if np.isfinite(xyz).all() else None
        if base_xyz is not None and (show_comp or show_zero):
            _put(out, f"Base XYZ ({base_xyz[0]}, {base_xyz[1]}, {base_xyz[2]}) mm", width // 4, line + 15, MUTED, 0.38)
        if click_uv is not None and side == click_side:
            errors = [f"{label} {rec[key]['click_error_px']:.1f}px"
                      for key, label in (("comp", "Comp"), ("zero_deg", "0 deg"))
                      if "click_error_px" in rec[key]]
            _put(out, "Click  " + " / ".join(errors), width * 3 // 5, line + 15, TEXT, 0.38)

    _put(out, "Space freeze / resume    0 baseline    C comp    A axes    S save    Q quit",
         12, height + panel_height - 9, MUTED, 0.36)
    return out


class Ros2HeadStream:
    """Persistent read-only SSH stream of synchronized head RGB + /joint_states from 10.192.1.4."""

    def __init__(
        self,
        host: str,
        color_topic: str,
        joint_topic: str,
        ros_setup: str,
        ros_domain_id: int,
        max_skew_ms: float,
        fps: float,
        ssh_key: str | None = None,
    ):
        self.host = host
        self.color_topic = color_topic
        self.joint_topic = joint_topic
        self.ros_setup = ros_setup
        self.ros_domain_id = ros_domain_id
        self.max_skew_ms = max_skew_ms
        self.fps = fps
        self.ssh_key = ssh_key
        self._proc = None
        self._thread = None
        self._lock = threading.Lock()
        self._latest = None
        self._error = None
        self._stop = threading.Event()

    def start(self) -> None:
        ros_setup_escaped = self.ros_setup.replace("'", "'\\''")
        min_dt = 1.0 / max(1.0, self.fps)
        remote = f"""source '{ros_setup_escaped}'
export ROS_DOMAIN_ID={int(self.ros_domain_id)}
python3 -u - <<'PY'
import base64, json, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState

rclpy.init()
node = rclpy.create_node('sp_vision_live_overlay')
images, states = [], []
limit_ns = {int(self.max_skew_ms * 1_000_000)!r}
min_dt = {min_dt!r}
last_sent = 0.0

def stamp(msg):
    return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec

def image_cb(msg):
    images.append((stamp(msg), bytes(msg.data)))
    del images[:-15]

def state_cb(msg):
    states.append((stamp(msg), dict(zip(msg.name, msg.position))))
    del states[:-100]

node.create_subscription(CompressedImage, {json.dumps(self.color_topic)}, image_cb, qos_profile_sensor_data)
node.create_subscription(JointState, {json.dumps(self.joint_topic)}, state_cb, qos_profile_sensor_data)

try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.monotonic()
        if now - last_sent < min_dt or not images or not states:
            continue
        img = images[-1]
        st = min(states, key=lambda x: abs(x[0] - img[0]))
        skew_ns = abs(st[0] - img[0])
        if skew_ns <= limit_ns:
            last_sent = now
            line = "__FRAME__" + json.dumps({{
                "image_b64": base64.b64encode(img[1]).decode("ascii"),
                "skew_ms": skew_ns / 1e6,
                "joints": st[1],
            }})
            print(line, flush=True)
except (BrokenPipeError, KeyboardInterrupt):
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
"""
        cmd = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
        if self.ssh_key:
            cmd.extend(["-o", "IdentitiesOnly=yes", "-i", str(Path(self.ssh_key).expanduser())])
        cmd.extend([self.host, "bash --noprofile --norc -s"])
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        assert self._proc.stdin is not None
        self._proc.stdin.write(remote.encode())
        self._proc.stdin.close()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        try:
            for raw_line in self._proc.stdout:
                if self._stop.is_set():
                    break
                text = raw_line.decode(errors="replace").strip()
                if not text.startswith("__FRAME__"):
                    continue
                payload = json.loads(text[len("__FRAME__"):])
                jpg = base64.b64decode(payload.pop("image_b64"))
                img = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    continue
                with self._lock:
                    self._latest = (img, payload)
        except Exception as err:
            with self._lock:
                self._error = str(err)
        finally:
            if not self._stop.is_set() and self._proc and self._proc.stderr:
                err_txt = self._proc.stderr.read().decode(errors="replace").strip()
                if err_txt:
                    with self._lock:
                        self._error = err_txt

    def latest(self):
        with self._lock:
            return self._latest, self._error

    def close(self) -> None:
        self._stop.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=2.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass


def main() -> int:
    script_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--head-config", type=Path, default=script_dir / "configs/head_config.json")
    parser.add_argument("--head-session", type=Path, default=script_dir / "data/head")
    parser.add_argument("--left-config", type=Path, default=script_dir / "configs/wrist_left_config.json")
    parser.add_argument("--left-session", type=Path, default=script_dir / "data/left_wrist_run2")
    parser.add_argument("--right-config", type=Path, default=script_dir / "configs/wrist_config.json")
    parser.add_argument("--right-session", type=Path, default=script_dir / "data/right_wrist")
    parser.add_argument("--host", default="guest@10.192.1.4")
    parser.add_argument("--ssh-key", default=None)
    parser.add_argument("--fps", type=float, default=6.0)
    parser.add_argument("--output", type=Path, default=script_dir / "data/visual_ros2")
    args = parser.parse_args()

    cfg_h = common.load_config(args.head_config)
    intr_h = common.read_json(args.head_session / "head_intrinsics.json")
    ext_h = common.read_json(args.head_session / "head_extrinsics.json")
    image_size = tuple(intr_h["image_size"])
    K_h = np.asarray(intr_h["camera_matrix"], dtype=np.float64)
    D_h = np.asarray(intr_h["distortion"], dtype=np.float64)
    T_pitch_head = np.asarray(ext_h["T_pitch_camera"], dtype=np.float64)
    model = common.UrdfKinematics(common.config_path(cfg_h, cfg_h["robot"]["urdf"]))

    sides = {}
    if args.side in ("left", "both"):
        print("Fitting left wrist models from", args.left_session, "...")
        cfg_l = cw.load_config(args.left_config)
        sides["left"] = fit_wrist_models(cfg_l, args.left_session, model, roll_idx=1)
        print(f"  Left  comp = {math.degrees(sides['left']['off_rad']):+.2f} deg (fit RMS {sides['left']['rms_mm']:.1f} mm)")
    if args.side in ("right", "both"):
        print("Fitting right wrist models from", args.right_session, "...")
        cfg_r = cw.load_config(args.right_config)
        sides["right"] = fit_wrist_models(cfg_r, args.right_session, model, roll_idx=8)
        print(f"  Right comp = {math.degrees(sides['right']['off_rad']):+.2f} deg (fit RMS {sides['right']['rms_mm']:.1f} mm)")

    stream = Ros2HeadStream(
        host=args.host,
        color_topic="/camera/top/color/image_raw/compressed",
        joint_topic="/joint_states",
        ros_setup="/opt/ros/foxy/setup.bash",
        ros_domain_id=0,
        max_skew_ms=100.0,
        fps=args.fps,
        ssh_key=args.ssh_key,
    )
    print(f"Starting read-only ROS 2 stream from {args.host} ...")
    print("Click lens to freeze and measure the nearest wrist | Right click clears")
    print("Keys: Space=freeze/resume | 0=baseline | c=comp | a=axes | s=save | q=quit")
    stream.start()

    window = "Wrist cameras in head RGB (read-only)"
    cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
    click_uv = None
    click_side = None
    frozen = False
    show_zero = True
    show_comp = True
    show_axes = True
    current_frame = None
    displayed_projections = {}

    def on_mouse(event, x, y, _flags, _param):
        nonlocal click_uv, click_side, frozen
        if event == cv2.EVENT_RBUTTONDOWN:
            click_uv, click_side = None, None
        if event != cv2.EVENT_LBUTTONDOWN or current_frame is None:
            return
        height, width = current_frame[0].shape[:2]
        if 0 <= x < width and 0 <= y < height:
            side = choose_click_side(displayed_projections, (x, y), show_comp, show_zero)
            if side is not None:
                click_uv, click_side = (x, y), side
                frozen = True

    cv2.setMouseCallback(window, on_mouse)
    try:
        while True:
            if not frozen:
                item, err = stream.latest()
                if err and item is None:
                    raise RuntimeError(f"Remote stream error: {err}")
                if item is not None:
                    current_frame = item
            if current_frame is None:
                key = cv2.waitKey(50) & 0xFF
                if key in (ord("q"), 27):
                    break
                continue

            img, payload = current_frame
            if (img.shape[1], img.shape[0]) != image_size:
                raise ValueError(f"Head RGB is {img.shape[1]}x{img.shape[0]}, "
                                 f"but the calibration is {image_size[0]}x{image_size[1]}")
            joints = payload["joints"]
            head_q2 = extract_head_q2(joints)
            T_base_head = common.head_matrix(cfg_h, model, head_q2) @ T_pitch_head
            T_head_base = common.invert(T_base_head)

            projections = {}
            snapshot_info = {
                "skew_ms": payload["skew_ms"], "image_size": image_size, "head_q2": head_q2,
                "click_uv": click_uv, "click_side": click_side, "sides": {},
            }
            for side_name, info in sides.items():
                cfg_s = info["cfg"]
                arm_q14 = cw.arm_state(cfg_s, joints)
                q_c = list(arm_q14)
                q_c[info["roll_idx"]] += info["off_rad"]
                T_bw_c = cw.mount_matrix(cfg_s, model, q_c) @ info["Xc"]
                T_bw_0 = cw.mount_matrix(cfg_s, model, arm_q14) @ info["X0"]
                side_rec = {}
                projections[side_name] = {}
                for mode, T_bw, key in (("comp", T_bw_c, "comp"), ("zero", T_bw_0, "zero_deg")):
                    pose = project_frame_points(T_head_base @ T_bw, K_h, D_h, img.shape)
                    projections[side_name][mode] = pose
                    xyz_base = T_bw[:3, 3]
                    record = {
                        "base_xyz_m": xyz_base.tolist(),
                        "head_xyz_m": pose.xyz.tolist() if np.isfinite(pose.xyz).all() else None,
                        "pixel_uv": pose.uv.tolist() if pose.uv is not None else None,
                        "projection_status": pose.status,
                    }
                    if mode == "comp":
                        record["offset_deg"] = math.degrees(info["off_rad"])
                    if click_uv is not None and click_side == side_name and pose.status == "in frame":
                        record["click_error_px"] = float(np.linalg.norm(pose.uv - click_uv))
                    side_rec[key] = record
                snapshot_info["sides"][side_name] = side_rec

            out = render_preview(img, projections, snapshot_info["sides"], payload["skew_ms"], frozen,
                                 show_comp, show_zero, show_axes, click_uv, click_side)
            displayed_projections = projections
            cv2.imshow(window, out)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord(" "):
                frozen = not frozen
                if not frozen:
                    click_uv, click_side = None, None
            elif key == ord("0"):
                show_zero = not show_zero
            elif key == ord("c"):
                show_comp = not show_comp
            elif key == ord("a"):
                show_axes = not show_axes
            elif key == ord("s"):
                args.output.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%Y%m%d-%H%M%S")
                png_p = args.output / f"overlay-{stamp}.png"
                json_p = args.output / f"overlay-{stamp}.json"
                if not cv2.imwrite(str(png_p), out):
                    raise OSError(f"Could not save {png_p}")
                common.write_json(json_p, snapshot_info)
                print(f"Saved {png_p} and {json_p}")
    finally:
        stream.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
