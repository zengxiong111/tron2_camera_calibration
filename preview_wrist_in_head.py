#!/usr/bin/env python3
"""Read-only live overlay of calibrated wrist camera center & XYZ axes in head RGB via ROS 2 SSH."""
from __future__ import annotations

import argparse
import base64
import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import minimize_scalar

cv2.ocl.setUseOpenCL(False)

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


def project_frame_points(T_head_wrist: np.ndarray, K: np.ndarray, D: np.ndarray, axis_len: float = 0.05):
    pts_w = np.array([
        [0.0, 0.0, 0.0],
        [axis_len, 0.0, 0.0],
        [0.0, axis_len, 0.0],
        [0.0, 0.0, axis_len],
    ], dtype=np.float64)
    pts_h = (T_head_wrist[:3, :3] @ pts_w.T).T + T_head_wrist[:3, 3]
    if pts_h[0, 2] <= 0.05:
        return None
    uv, _ = cv2.projectPoints(pts_h, np.zeros(3), np.zeros(3), K, D)
    return uv.reshape(-1, 2), pts_h[0]


def draw_overlay(
    image: np.ndarray,
    uv_pts: np.ndarray,
    label: str,
    center_color: tuple[int, int, int],
    draw_axes: bool = True,
) -> None:
    o = tuple(np.rint(uv_pts[0]).astype(int))
    h, w = image.shape[:2]
    in_view = (0 <= o[0] < w and 0 <= o[1] < h)
    if draw_axes:
        # Optical axes: X=Red, Y=Green, Z=Blue (BGR in OpenCV)
        for pt, col in zip(uv_pts[1:], ((0, 0, 255), (0, 255, 0), (255, 140, 0))):
            p = tuple(np.rint(pt).astype(int))
            cv2.line(image, o, p, col, 2, cv2.LINE_AA)
    if in_view:
        cv2.circle(image, o, 7, center_color, 2, cv2.LINE_AA)
        cv2.circle(image, o, 2, center_color, -1, cv2.LINE_AA)
        cv2.putText(
            image, label, (o[0] + 10, o[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, center_color, 2, cv2.LINE_AA,
        )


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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--head-config", type=Path, default=Path("configs/head_config.json"))
    parser.add_argument("--head-session", type=Path, default=Path("data/head"))
    parser.add_argument("--left-config", type=Path, default=Path("configs/wrist_left_config.json"))
    parser.add_argument("--left-session", type=Path, default=Path("data/left_wrist_run2"))
    parser.add_argument("--right-config", type=Path, default=Path("configs/wrist_config.json"))
    parser.add_argument("--right-session", type=Path, default=Path("data/right_wrist"))
    parser.add_argument("--host", default="guest@10.192.1.4")
    parser.add_argument("--ssh-key", default=None)
    parser.add_argument("--fps", type=float, default=6.0)
    parser.add_argument("--output", type=Path, default=Path("data/visual_ros2"))
    args = parser.parse_args()

    cfg_h = common.load_config(args.head_config)
    intr_h = common.read_json(args.head_session / "head_intrinsics.json")
    ext_h = common.read_json(args.head_session / "head_extrinsics.json")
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
    print("Keys: Space=freeze/resume | Click=measure pixel error to lens | 0=toggle 0deg | c=toggle comp | s=save | q=quit")
    stream.start()

    window = "Wrist Camera Center & Axes in Head RGB (Read-Only ROS2)"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    click_uv = [None]

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            click_uv[0] = (int(x), int(y))
        elif event == cv2.EVENT_RBUTTONDOWN:
            click_uv[0] = None

    cv2.setMouseCallback(window, on_mouse)

    frozen = False
    show_zero = True
    show_comp = True
    current_frame = None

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
            canvas = img.copy()
            joints = payload["joints"]
            head_q2 = extract_head_q2(joints)
            T_base_head = common.head_matrix(cfg_h, model, head_q2) @ T_pitch_head
            T_head_base = common.invert(T_base_head)

            hud_lines = [
                f"{'FROZEN' if frozen else 'LIVE'} | skew={payload['skew_ms']:.1f}ms | GREEN=comp  YELLOW=0deg | Space=freeze s=save q=quit"
            ]
            snapshot_info = {"skew_ms": payload["skew_ms"], "head_q2": head_q2, "click_uv": click_uv[0], "sides": {}}

            for side_name, info in sides.items():
                cfg_s = info["cfg"]
                arm_q14 = cw.arm_state(cfg_s, joints)
                tag = "L" if side_name == "left" else "R"
                side_rec = {}

                # Compensated (Green circle + RGB axes)
                q_c = list(arm_q14)
                q_c[info["roll_idx"]] += info["off_rad"]
                T_bw_c = cw.mount_matrix(cfg_s, model, q_c) @ info["Xc"]
                proj_c = project_frame_points(T_head_base @ T_bw_c, K_h, D_h)

                # Uncompensated 0 deg (Yellow circle)
                T_bw_0 = cw.mount_matrix(cfg_s, model, arm_q14) @ info["X0"]
                proj_0 = project_frame_points(T_head_base @ T_bw_0, K_h, D_h)

                if show_zero and proj_0 is not None:
                    uv0, _ = proj_0
                    draw_overlay(canvas, uv0, f"{tag}_0deg", (0, 255, 255), draw_axes=not show_comp)
                    p0_base = T_bw_0[:3, 3]
                    side_rec["zero_deg"] = {"base_xyz_m": p0_base.tolist(), "pixel_uv": uv0[0].tolist()}
                if show_comp and proj_c is not None:
                    uvc, _ = proj_c
                    draw_overlay(canvas, uvc, f"{tag}{math.degrees(info['off_rad']):+.1f}deg", (0, 255, 0), draw_axes=True)
                    pc_base = T_bw_c[:3, 3]
                    side_rec["comp"] = {
                        "offset_deg": math.degrees(info["off_rad"]),
                        "base_xyz_m": pc_base.tolist(),
                        "pixel_uv": uvc[0].tolist(),
                    }
                if show_zero and show_comp and proj_0 is not None and proj_c is not None:
                    cv2.line(
                        canvas,
                        tuple(np.rint(proj_0[0][0]).astype(int)),
                        tuple(np.rint(proj_c[0][0]).astype(int)),
                        (200, 200, 200), 1, cv2.LINE_AA,
                    )

                parts = [f"{tag}:"]
                if "comp" in side_rec:
                    xyz = side_rec["comp"]["base_xyz_m"]
                    uv = side_rec["comp"]["pixel_uv"]
                    parts.append(f"comp base=({xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f})m uv=({uv[0]:.0f},{uv[1]:.0f})")
                if "zero_deg" in side_rec:
                    uv0 = side_rec["zero_deg"]["pixel_uv"]
                    parts.append(f"0deg uv=({uv0[0]:.0f},{uv0[1]:.0f})")
                if click_uv[0] is not None:
                    cx, cy = click_uv[0]
                    if "comp" in side_rec:
                        uv = side_rec["comp"]["pixel_uv"]
                        dc = math.hypot(uv[0] - cx, uv[1] - cy)
                        parts.append(f"err_comp={dc:.1f}px")
                        side_rec["comp"]["click_error_px"] = dc
                    if "zero_deg" in side_rec:
                        uv0 = side_rec["zero_deg"]["pixel_uv"]
                        d0 = math.hypot(uv0[0] - cx, uv0[1] - cy)
                        parts.append(f"err_0deg={d0:.1f}px")
                        side_rec["zero_deg"]["click_error_px"] = d0
                hud_lines.append(" ".join(parts))
                snapshot_info["sides"][side_name] = side_rec

            if click_uv[0] is not None:
                cx, cy = click_uv[0]
                cv2.drawMarker(canvas, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 16, 2, cv2.LINE_AA)

            # Bottom HUD bar
            bar_h = 20 * len(hud_lines) + 10
            out = np.vstack([canvas, np.zeros((bar_h, canvas.shape[1], 3), dtype=np.uint8)])
            for i, line in enumerate(hud_lines):
                cv2.putText(
                    out, line, (8, canvas.shape[0] + 18 + i * 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 240, 240), 1, cv2.LINE_AA,
                )

            cv2.imshow(window, out)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord(" "):
                frozen = not frozen
            elif key == ord("0"):
                show_zero = not show_zero
            elif key == ord("c"):
                show_comp = not show_comp
            elif key == ord("s"):
                args.output.mkdir(parents=True, exist_ok=True)
                stamp = time.strftime("%Y%m%d-%H%M%S")
                png_p = args.output / f"overlay-{stamp}.png"
                json_p = args.output / f"overlay-{stamp}.json"
                cv2.imwrite(str(png_p), out)
                common.write_json(json_p, snapshot_info)
                print(f"Saved {png_p} and {json_p}")
    finally:
        stream.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
