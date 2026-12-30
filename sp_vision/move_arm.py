#!/usr/bin/env python3
"""Safely inspect or move TRON 2 arms via official WebSocket MoveJ / MoveP (ws://host:5000)."""
from __future__ import annotations

import argparse
import json
import math
import time
import uuid

import websocket

ARM_JOINTS = (
    "proximal_pitch",  # 0
    "proximal_roll",   # 1
    "proximal_yaw",    # 2
    "elbow",           # 3
    "wrist_yaw",       # 4
    "wrist_pitch",     # 5
    "wrist_roll",      # 6
)

MAX_JOINT_DELTA_RAD = 0.30   # default safety cap for --delta
MAX_CARTESIAN_STEP_M = 0.10  # 10 cm safety cap for movep
WRIST_ROLL_HARD_CAP = 1.5708  # +/-90 deg XML physical limit


def sniff_accid(ws, wait_s: float = 1.0) -> str | None:
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            raw = ws.recv()
        except Exception:
            break
        if not raw:
            break
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and isinstance(msg.get("accid"), str) and msg["accid"]:
            return msg["accid"]
    return None


def ws_request(ws, accid: str, title: str, data: dict, timeout_s: float = 5.0) -> dict:
    guid = str(uuid.uuid4())
    expected = "response_" + title[len("request_"):]
    ws.send(json.dumps({
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": guid,
        "data": data,
    }, ensure_ascii=False))
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            raw = ws.recv()
        except Exception:
            continue
        if not raw:
            continue
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and msg.get("title") == expected and msg.get("guid") == guid:
            return msg
    raise TimeoutError(f"Timed out waiting for {expected}")


def resolve_joint_index(side: str, joint_spec: str) -> tuple[int, str]:
    offset = 0 if side == "left" else 7
    if joint_spec.isdigit():
        idx = int(joint_spec)
        if not 0 <= idx <= 6:
            raise ValueError("Joint index must be 0..6")
        return offset + idx, f"{ARM_JOINTS[idx]}_{'L' if side == 'left' else 'R'}"
    key = joint_spec.lower().replace("_l_joint", "").replace("_r_joint", "").replace("_joint", "")
    if key not in ARM_JOINTS:
        raise ValueError(f"Unknown joint {joint_spec!r}; choose 0..6 or one of {ARM_JOINTS}")
    idx = ARM_JOINTS.index(key)
    return offset + idx, f"{key}_{'L' if side == 'left' else 'R'}"


def execute_arm14_movej(
    ws,
    accid: str,
    before14: list[float],
    target14: list[float],
    min_time: float,
    max_speed_rad_s: float = 0.35,
    confirm: bool = True,
    readback: bool = True,
) -> int:
    max_delta = max(abs(t - b) for t, b in zip(target14, before14))
    duration = max(min_time, 2.0, max_delta / max_speed_rad_s)
    print(f"Planned MoveJ (duration={duration:.1f}s, max_delta={math.degrees(max_delta):.1f} deg):")
    for side_label, off in (("Left ", 0), ("Right", 7)):
        diffs = [abs(target14[off + i] - before14[off + i]) for i in range(7)]
        if max(diffs) < 1e-4:
            continue
        b_deg = [round(math.degrees(before14[off + i]), 1) for i in range(7)]
        t_deg = [round(math.degrees(target14[off + i]), 1) for i in range(7)]
        print(f"  {side_label} before (deg): {b_deg}")
        print(f"  {side_label} target (deg): {t_deg}")
    if confirm:
        ans = input("Ensure path is clear of table/torso. Proceed? [y/N]: ").strip().lower()
        if ans not in ("y", "yes"):
            print("Cancelled.")
            return 0
    resp = ws_request(ws, accid, "request_movej", {"time": duration, "joint": target14})
    print("Response:", resp)
    if readback and resp.get("data", {}).get("result") == "success":
        time.sleep(duration + 0.6)
        after_resp = ws_request(ws, accid, "request_get_joint_state", {})
        after14 = [float(v) for v in after_resp["data"]["q"][:14]]
        for side_label, off in (("Left ", 0), ("Right", 7)):
            diffs = [abs(target14[off + i] - before14[off + i]) for i in range(7)]
            if max(diffs) < 1e-4:
                continue
            a_deg = [round(math.degrees(after14[off + i]), 2) for i in range(7)]
            e_deg = [round(math.degrees(after14[off + i] - target14[off + i]), 2) for i in range(7)]
            print(f"  {side_label} reached (deg): {a_deg}")
            print(f"  {side_label} error   (deg): {e_deg}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default=None)
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("info", help="Read-only: show all 16 joints (rad & deg) and dual-arm TCP poses")

    mj = sub.add_parser("movej", help="Move one arm joint via MoveJ (keeps other 13 joints fixed)")
    mj.add_argument("--side", choices=("left", "right"), required=True)
    mj.add_argument("--joint", required=True, help="0..6 or name: proximal_pitch/roll/yaw, elbow, wrist_yaw/pitch/roll")
    mode = mj.add_mutually_exclusive_group(required=True)
    mode.add_argument("--delta", type=float, help="Relative angle change in rad (|delta| <= 0.30)")
    mode.add_argument("--target", type=float, help="Absolute target angle in rad")
    mode.add_argument("--target-deg", type=float, help="Absolute target angle in degrees")
    mj.add_argument("--time", type=float, default=3.0)
    mj.add_argument("--no-readback", action="store_true", help="Do not wait and read back actual reached angle")

    zr = sub.add_parser("zero", help="Move all 7 joints of left/right (or all 14 for both) to 0 deg")
    zr.add_argument("--side", choices=("left", "right", "both"), default="both")
    zr.add_argument("--time", type=float, default=4.0, help="Minimum duration in seconds (auto-extended for large moves)")
    zr.add_argument("--yes", action="store_true", help="Skip interactive confirmation prompt")
    zr.add_argument("--no-readback", action="store_true")

    sd = sub.add_parser("set-deg", help="Set all 7 joint targets (deg) for left or right arm in one MoveJ")
    sd.add_argument("--side", choices=("left", "right"), required=True)
    sd.add_argument("--angles", type=float, nargs=7, required=True, metavar=("P", "R", "Y", "E", "WY", "WP", "WR"))
    sd.add_argument("--time", type=float, default=4.0)
    sd.add_argument("--yes", action="store_true")
    sd.add_argument("--no-readback", action="store_true")

    mp = sub.add_parser("movep", help="Safely nudge one arm TCP in base_Link XYZ via MoveP")
    mp.add_argument("--side", choices=("left", "right"), required=True)
    mp.add_argument("--dx", type=float, default=0.0, help="Delta X in meters (+forward)")
    mp.add_argument("--dy", type=float, default=0.0, help="Delta Y in meters (+left)")
    mp.add_argument("--dz", type=float, default=0.0, help="Delta Z in meters (+up)")
    mp.add_argument("--time", type=float, default=3.0)

    args = parser.parse_args()
    ws = websocket.create_connection(f"ws://{args.host}:{args.port}", timeout=5.0)
    try:
        accid = args.accid or sniff_accid(ws) or "DACH_TRON2A_001"
        q_resp = ws_request(ws, accid, "request_get_joint_state", {})
        q = [float(v) for v in q_resp["data"]["q"]]
        p_resp = ws_request(ws, accid, "request_get_move_pose", {})
        p = p_resp["data"]

        if args.cmd == "info":
            print(f"Connected accid={accid}")
            print("Joints order    :", list(ARM_JOINTS))
            print("Left  arm (deg) :", [round(math.degrees(v), 2) for v in q[0:7]])
            print("Right arm (deg) :", [round(math.degrees(v), 2) for v in q[7:14]])
            print("Head [p,y](deg) :", [round(math.degrees(v), 2) for v in q[14:16]])
            print("Left  TCP pos(m):", [round(float(v), 4) for v in p["left_position"]], "quat(wxyz):", [round(float(v), 4) for v in p["left_quat"]])
            print("Right TCP pos(m):", [round(float(v), 4) for v in p["right_position"]], "quat(wxyz):", [round(float(v), 4) for v in p["right_quat"]])
            return 0

        if args.cmd == "zero":
            target14 = list(q[:14])
            if args.side in ("left", "both"):
                target14[0:7] = [0.0] * 7
            if args.side in ("right", "both"):
                target14[7:14] = [0.0] * 7
            return execute_arm14_movej(
                ws, accid, q[:14], target14, args.time,
                confirm=not args.yes, readback=not args.no_readback,
            )

        if args.cmd == "set-deg":
            target14 = list(q[:14])
            off = 0 if args.side == "left" else 7
            target14[off:off + 7] = [math.radians(a) for a in args.angles]
            return execute_arm14_movej(
                ws, accid, q[:14], target14, args.time,
                confirm=not args.yes, readback=not args.no_readback,
            )

        if args.cmd == "movej":
            idx, label = resolve_joint_index(args.side, args.joint)
            arm14 = list(q[:14])
            before = arm14[idx]
            if args.delta is not None:
                if abs(args.delta) > MAX_JOINT_DELTA_RAD:
                    raise ValueError(f"|delta|={abs(args.delta):.3f} exceeds safety cap {MAX_JOINT_DELTA_RAD} rad")
                target = before + args.delta
            elif args.target is not None:
                target = args.target
            else:
                target = math.radians(args.target_deg)

            if label.startswith("wrist_roll") and abs(target) > WRIST_ROLL_HARD_CAP + 1e-4:
                raise ValueError(f"wrist_roll target {math.degrees(target):.1f} deg exceeds +/-90 deg hard cap")

            duration = max(args.time, 1.5, abs(target - before) / 0.5)
            arm14[idx] = target
            print(
                f"MoveJ {label} (joint[{idx}]): "
                f"{before:.4f} rad ({math.degrees(before):.1f} deg) -> "
                f"{target:.4f} rad ({math.degrees(target):.1f} deg) in {duration:.1f}s"
            )
            resp = ws_request(ws, accid, "request_movej", {"time": duration, "joint": arm14})
            print("Response:", resp)
            if not args.no_readback and resp.get("data", {}).get("result") == "success":
                time.sleep(duration + 0.6)
                after_resp = ws_request(ws, accid, "request_get_joint_state", {})
                after = float(after_resp["data"]["q"][idx])
                print(
                    f"Reached {label}: {after:.4f} rad ({math.degrees(after):.2f} deg) | "
                    f"error = {math.degrees(after - target):+.2f} deg"
                )
            return 0

        if args.cmd == "movep":
            if args.time < 1.5:
                raise ValueError("Keep --time >= 1.5s for safe arm motion")
            step = math.sqrt(args.dx**2 + args.dy**2 + args.dz**2)
            if step == 0.0:
                raise ValueError("Provide at least one non-zero --dx/--dy/--dz")
            if step > MAX_CARTESIAN_STEP_M:
                raise ValueError(f"Step {step:.3f} m exceeds safety cap {MAX_CARTESIAN_STEP_M} m")
            lpos = [float(v) for v in p["left_position"]]
            lquat = [float(v) for v in p["left_quat"]]
            rpos = [float(v) for v in p["right_position"]]
            rquat = [float(v) for v in p["right_quat"]]
            target_pos = lpos if args.side == "left" else rpos
            before = list(target_pos)
            target_pos[0] += args.dx
            target_pos[1] += args.dy
            target_pos[2] += args.dz
            print(f"MoveP {args.side}: {[round(v,4) for v in before]} -> {[round(v,4) for v in target_pos]} m in {args.time:.1f}s")
            resp = ws_request(ws, accid, "request_movep", {"time": args.time, "pos": lpos + lquat + rpos + rquat})
            print("Response:", resp)
            return 0
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
