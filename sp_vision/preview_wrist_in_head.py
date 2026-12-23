#!/usr/bin/env python3
"""Read-only live overlay of calibrated wrist camera center & XYZ axes in head RGB via ROS 2 SSH."""
from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from . import calibration as common
from . import calibration_wrist as wrist
from . import capture_head_ros2
from .calibration_bundle import add_config_arguments, load_calibrations
from .capture_stream import SshCaptureStream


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


def project_wrists(image, sample, sides, click_uv=None, click_side=None):
    """Compare FK with and without the saved offset, holding camera mounts fixed."""
    head = next(iter(sides.values()))
    if image.shape[1::-1] != head.size:
        raise ValueError(f"Head RGB size differs from calibration {head.size}")
    joints = sample["joints"]
    projections = {}
    snapshot = {
        "skew_ms": sample["state_skew_ms"], "image_size": head.size,
        "image_stamp_ns": sample["image_stamp_ns"], "joint_stamp_ns": sample["joint_stamp_ns"],
        "head_q2": [joints[name] for name in head.head_names],
        "click_uv": click_uv, "click_side": click_side, "sides": {},
    }
    for side, cal in sides.items():
        corrected, base_head = cal.camera_poses(joints)
        measured = wrist.arm_state(cal.config, joints)
        baseline = wrist.mount_matrix(cal.config, cal.model, measured) @ cal.wrist_mount
        offset = cal.joint_compensation[2] if cal.joint_compensation else 0.
        projections[side] = {}
        records = {"calibration_id": cal.calibration_id}
        for mode, base_wrist, key in (("comp", corrected, "comp"), ("zero", baseline, "zero_deg")):
            relative = common.invert(base_head) @ base_wrist
            pose = project_frame_points(relative, cal.k, cal.distortion, image.shape)
            projections[side][mode] = pose
            record = {
                "base_xyz_m": base_wrist[:3, 3].tolist(),
                "head_xyz_m": pose.xyz.tolist() if np.isfinite(pose.xyz).all() else None,
                "pixel_uv": pose.uv.tolist() if pose.uv is not None else None,
                "projection_status": pose.status,
            }
            if mode == "comp":
                record["offset_deg"] = math.degrees(offset)
            if click_uv is not None and click_side == side and pose.status == "in frame":
                record["click_error_px"] = float(np.linalg.norm(pose.uv - click_uv))
            records[key] = record
        snapshot["sides"][side] = records
    return projections, snapshot


def preview(stream, sides, output):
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
                item = stream.latest()
                if item is not None:
                    current_frame = item
            if current_frame is None:
                key = cv2.waitKey(50) & 0xFF
                if key in (ord("q"), 27):
                    break
                continue

            img, payload = current_frame
            projections, snapshot_info = project_wrists(img, payload, sides, click_uv, click_side)
            out = render_preview(img, projections, snapshot_info["sides"], payload["state_skew_ms"], frozen,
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
                output.mkdir(parents=True, exist_ok=True)
                stamp = time.time_ns()
                png_p = output / f"overlay-{stamp}.png"
                json_p = output / f"overlay-{stamp}.json"
                if not cv2.imwrite(str(png_p), out):
                    raise OSError(f"Could not save {png_p}")
                common.write_json(json_p, snapshot_info)
                print(f"Saved {png_p} and {json_p}")
    finally:
        cv2.destroyAllWindows()
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    add_config_arguments(parser)
    capture_head_ros2.add_ssh_arguments(parser)
    parser.add_argument("--bundle", type=Path, required=True)
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--fps", type=float, default=6.0)
    parser.add_argument("--output", type=Path, default=Path("data/visual_ros2"))
    args = parser.parse_args(argv)
    try:
        sides = load_calibrations(args.bundle, args.head_config, args.left_config, args.right_config)
        if args.side != "both":
            sides = {args.side: sides[args.side]}
        head = next(iter(sides.values()))
        source = capture_head_ros2.settings(head.head_config, args)
        names = set(head.head_names)
        for cal in sides.values():
            names.update(cal.arm_names)
        with SshCaptureStream(**source, joint_names=sorted(names), fps=args.fps) as stream:
            return preview(stream, sides, args.output)
    except (OSError, ValueError, RuntimeError, KeyError, cv2.error) as error:
        print(f"Preview unavailable: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
