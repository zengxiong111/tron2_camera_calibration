#!/usr/bin/env python3
"""Capture head color and synchronized ROS 2 feedback over SSH."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

import numpy as np

if __package__:
    from . import calibration as common
    from .capture_stream import SshCaptureStream, capture_once
else:
    import calibration as common
    from capture_stream import SshCaptureStream, capture_once


HEAD_TOPIC = "/camera/top/color/image_raw/compressed"
HEAD_JOINTS = ("head_pitch_Joint", "head_yaw_Joint")


def extract_head_q2(joints: dict[str, float]) -> list[float]:
    for pitch_key, yaw_key in (
        ("head_pitch_Joint", "head_yaw_Joint"),
        ("head_pitch_joint", "head_yaw_joint"),
        ("head_pitch", "head_yaw"),
    ):
        if pitch_key in joints and yaw_key in joints:
            vals = [float(joints[pitch_key]), float(joints[yaw_key])]
            if np.isfinite(vals).all():
                return vals
    pitch_hits = [k for k in joints if "head" in k.lower() and "pitch" in k.lower()]
    yaw_hits = [k for k in joints if "head" in k.lower() and "yaw" in k.lower()]
    if len(pitch_hits) == 1 and len(yaw_hits) == 1:
        vals = [float(joints[pitch_hits[0]]), float(joints[yaw_hits[0]])]
        if np.isfinite(vals).all():
            return vals
    raise ValueError(
        f"Cannot find head pitch/yaw in /joint_states. Available joints: {sorted(joints.keys())}"
    )


def capture_pair(host, color_topic, joint_topic, ros_setup, ros_domain_id, max_skew_ms,
                 timeout_s, identity_file=None):
    """Compatibility entry point for clients that only need one sample."""
    return capture_once(SshCaptureStream(
        host, color_topic, joint_topic=joint_topic, ros_setup=ros_setup,
        ros_domain_id=ros_domain_id, max_skew_ms=max_skew_ms, timeout_s=timeout_s,
        identity_file=identity_file,
    ))


def add_ssh_arguments(parser):
    parser.add_argument("--host", help="SSH destination (default guest@10.192.1.4)")
    parser.add_argument("--ssh-key", type=Path, help="SSH private key path")
    parser.add_argument("--ros-setup", help="remote ROS 2 setup script")
    parser.add_argument("--ros-domain-id", type=int)
    parser.add_argument("--color-topic")
    parser.add_argument("--joint-topic")


def settings(config, args):
    capture = config.get("capture", {})
    profile_path = capture.get("profile")
    profile = {}
    if profile_path:
        path = common.config_path(config, profile_path)
        if path.is_file():
            profile = common.read_json(path).get("camera", {})
    configured_key = capture.get("ssh_identity_file")
    key = args.ssh_key or (common.config_path(config, configured_key) if configured_key else None)
    domain_id = args.ros_domain_id
    if domain_id is None:
        domain_id = capture.get("ros_domain_id", 0)
    return {
        "host": args.host or capture.get("host") or "guest@10.192.1.4",
        "topic": args.color_topic or capture.get("color_topic") or profile.get("color_topic") or HEAD_TOPIC,
        "joint_topic": args.joint_topic or capture.get("joint_topic") or profile.get("joint_state_topic") or "/joint_states",
        "ros_setup": args.ros_setup or capture.get("ros_setup", "/opt/ros/foxy/setup.bash"),
        "ros_domain_id": domain_id,
        "timeout_s": float(capture.get("timeout_s", 8)),
        "max_skew_ms": min(float(capture.get("max_state_skew_ms", 100)),
                           float(profile.get("max_state_skew_ms", 100)),
                           float(config.get("quality", {}).get("max_state_skew_ms", 100))),
        "identity_file": key.expanduser() if key else None,
    }


def capture_command(config, args):
    if __package__:
        from .capture_session import run_capture
    else:
        from capture_session import run_capture

    source = settings(config, args)
    default_names = config.get("robot", {}).get("head_joint_names", HEAD_JOINTS)
    feedback_names = tuple(config.get("capture", {}).get("head_joint_names", default_names))
    if len(feedback_names) != 2 or len(set(feedback_names)) != 2:
        raise ValueError("capture.head_joint_names must name pitch and yaw once each")
    if getattr(args, "probe", False):
        image, sample = capture_once(SshCaptureStream(**source))
        head_q2 = extract_head_q2(sample["joints"])
        skew = abs(sample["image_stamp_ns"] - sample["joint_stamp_ns"]) / 1e6
        print(f"Image OK: shape={image.shape}, frame_id={sample['frame_id']}, skew_ms={skew:.2f}")
        print(f"Matched head_q2 [pitch, yaw] = {head_q2}")
        return
    if args.count < 1:
        raise ValueError("--count must be positive")
    model = common.robot_kinematics(config)
    nominal = common.nominal_camera_matrix(config, model)
    preview = common.read_json(args.preview_intrinsics) if args.preview_intrinsics else None

    def frame_for(_image, sample):
        if source["topic"] == HEAD_TOPIC and sample["frame_id"] != "top_color_optical_frame":
            raise ValueError("unexpected head camera frame ID")
        joints = sample["joints"]
        if all(name in joints for name in feedback_names):
            head_q2 = [joints[name] for name in feedback_names]
        else:
            head_q2 = extract_head_q2(joints)
        image_ns, joint_ns = sample["image_stamp_ns"], sample["joint_stamp_ns"]
        frame = {
            "schema_version": common.SCHEMA_VERSION,
            "timestamp_s": time.time(),
            "camera_id": "head_color_ros2",
            "camera_frame_id": sample["frame_id"],
            "head_q2": head_q2,
            "sensor_sync": {
                "transport": "ros2_ssh", "color_topic": source["topic"],
                "joint_state_topic": source["joint_topic"],
                "color_timestamp_ms": image_ns / 1e6, "joint_timestamp_ms": joint_ns / 1e6,
                "color_timestamp_ns": image_ns, "joint_timestamp_ns": joint_ns,
                "state_skew_ms": abs(image_ns - joint_ns) / 1e6,
                "state_alignment": "nearest_header_timestamp", "head_pitch_yaw": head_q2,
                "joints": joints, "stationary": sample["stationary"],
            },
        }
        common.check_frame_sync(frame, config)
        return frame

    def nominal_pose(frame):
        return common.head_matrix(config, model, frame["head_q2"]) @ nominal

    with SshCaptureStream(**source, joint_names=feedback_names if args.auto else ()) as stream:
        run_capture(config, args.session, args.count, args.append, args.auto, stream,
                    frame_for, nominal_pose, intrinsics=preview)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/head_config.json"))
    parser.add_argument("--session", type=Path, default=Path("data/head"))
    parser.add_argument("--count", type=int, default=40)
    parser.add_argument("--append", action="store_true")
    parser.add_argument("--auto", action="store_true")
    parser.add_argument("--preview-intrinsics", type=Path)
    parser.add_argument("--probe", action="store_true", help="read one synchronized image and head pose")
    add_ssh_arguments(parser)
    common.add_board_arguments(parser)
    args = parser.parse_args(argv)
    config = common.load_config(args.config)
    common.apply_board_arguments(config, args)
    capture_command(config, args)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"error: {error}", file=sys.stderr)
        sys.exit(2)
