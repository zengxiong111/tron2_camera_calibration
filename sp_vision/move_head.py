#!/usr/bin/env python3
"""Safely query or move the TRON 2 head via official WebSocket MoveH (ws://host:5000)."""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import time
import uuid


PITCH_LIMIT = (-0.65, 1.00)  # conservative inside URDF [-0.785, 1.047] rad
YAW_LIMIT = (-1.20, 1.20)    # conservative inside URDF [-1.571, 1.571] rad


class _WsClient:
    """Thin wrapper supporting either `websocket-client` or `websockets`."""

    def __init__(self, url: str, timeout: float = 5.0):
        self.url = url
        self.timeout = timeout
        self._mode = None
        self._ws = None
        self._loop = None

    def connect(self):
        try:
            import websocket  # websocket-client
            self._ws = websocket.create_connection(self.url, timeout=self.timeout)
            self._mode = "websocket-client"
            return
        except ImportError:
            pass
        try:
            import websockets
            self._loop = asyncio.new_event_loop()
            self._ws = self._loop.run_until_complete(
                websockets.connect(self.url, open_timeout=self.timeout)
            )
            self._mode = "websockets"
            return
        except ImportError as err:
            raise RuntimeError(
                "Missing WebSocket library. Run `pip install websocket-client` "
                "or use Cap-X/.venv/bin/python."
            ) from err

    def send(self, text: str):
        if self._mode == "websocket-client":
            self._ws.send(text)
        else:
            self._loop.run_until_complete(self._ws.send(text))

    def recv(self, timeout: float | None = None) -> str | None:
        t = self.timeout if timeout is None else timeout
        if self._mode == "websocket-client":
            self._ws.settimeout(t)
            try:
                return self._ws.recv()
            except Exception:
                return None
        try:
            return self._loop.run_until_complete(asyncio.wait_for(self._ws.recv(), timeout=t))
        except Exception:
            return None

    def close(self):
        if self._ws is None:
            return
        try:
            if self._mode == "websocket-client":
                self._ws.close()
            else:
                self._loop.run_until_complete(self._ws.close())
                self._loop.close()
        except Exception:
            pass


def sniff_accid(ws: _WsClient, wait_s: float = 1.0) -> str | None:
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        raw = ws.recv(timeout=max(0.1, deadline - time.monotonic()))
        if not raw:
            break
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and isinstance(msg.get("accid"), str) and msg["accid"]:
            return msg["accid"]
    return None


def ws_request(ws: _WsClient, accid: str, title: str, data: dict, timeout_s: float = 5.0) -> dict:
    guid = str(uuid.uuid4())
    expected = "response_" + title[len("request_"):]
    payload = {
        "accid": accid,
        "title": title,
        "timestamp": int(time.time() * 1000),
        "guid": guid,
        "data": data,
    }
    ws.send(json.dumps(payload, ensure_ascii=False))
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = ws.recv(timeout=max(0.1, deadline - time.monotonic()))
        if not raw:
            continue
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            continue
        if isinstance(msg, dict) and msg.get("title") == expected and msg.get("guid") == guid:
            return msg
    raise TimeoutError(f"Timed out waiting for {expected} (check accid={accid!r} and robot mode)")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="10.192.1.2")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--accid", default=None, help="Robot SN (from 10.192.1.2:8080/#/tron/robot-info)")
    parser.add_argument("--info", action="store_true", help="Read-only: print accid and current head [pitch, yaw]")
    parser.add_argument("--pitch", type=float, default=None, help="Target head pitch in rad")
    parser.add_argument("--yaw", type=float, default=None, help="Target head yaw in rad")
    parser.add_argument("--delta-pitch", type=float, default=None, help="Relative pitch change in rad")
    parser.add_argument("--delta-yaw", type=float, default=None, help="Relative yaw change in rad")
    parser.add_argument("--time", type=float, default=2.0, help="Motion duration in seconds (default 2.0)")
    args = parser.parse_args()

    if args.time < 1.0:
        raise ValueError("Keep --time >= 1.0s for safe, smooth head motion.")

    ws = _WsClient(f"ws://{args.host}:{args.port}")
    ws.connect()
    try:
        detected = sniff_accid(ws, wait_s=1.0)
        accid = args.accid or detected or "DACH_TRON2A_001"
        print(f"Connected ws://{args.host}:{args.port} | accid={accid} (sniffed={detected})")

        state_resp = ws_request(ws, accid, "request_get_joint_state", {})
        q = state_resp.get("data", {}).get("q", [])
        if len(q) != 16:
            raise RuntimeError(f"Unexpected joint state response: {state_resp}")
        cur_pitch, cur_yaw = float(q[14]), float(q[15])
        print(
            f"Current head [pitch, yaw] = [{cur_pitch:.4f}, {cur_yaw:.4f}] rad "
            f"({math.degrees(cur_pitch):.1f} deg, {math.degrees(cur_yaw):.1f} deg)"
        )

        if args.info or (
            args.pitch is None and args.yaw is None
            and args.delta_pitch is None and args.delta_yaw is None
        ):
            return 0

        target_pitch = cur_pitch if args.pitch is None else args.pitch
        target_yaw = cur_yaw if args.yaw is None else args.yaw
        if args.delta_pitch is not None:
            target_pitch = cur_pitch + args.delta_pitch
        if args.delta_yaw is not None:
            target_yaw = cur_yaw + args.delta_yaw

        if not (PITCH_LIMIT[0] <= target_pitch <= PITCH_LIMIT[1]):
            raise ValueError(f"Target pitch {target_pitch:.3f} rad outside safe range {PITCH_LIMIT}")
        if not (YAW_LIMIT[0] <= target_yaw <= YAW_LIMIT[1]):
            raise ValueError(f"Target yaw {target_yaw:.3f} rad outside safe range {YAW_LIMIT}")

        print(
            f"Sending MoveH -> [pitch, yaw] = [{target_pitch:.4f}, {target_yaw:.4f}] rad "
            f"({math.degrees(target_pitch):.1f} deg, {math.degrees(target_yaw):.1f} deg) in {args.time:.1f}s"
        )
        resp = ws_request(
            ws, accid, "request_moveh", {"time": args.time, "joint": [target_pitch, target_yaw]}
        )
        print(f"Response: {resp}")
        return 0
    finally:
        ws.close()


if __name__ == "__main__":
    raise SystemExit(main())
