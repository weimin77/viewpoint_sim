"""Guarded RoboFlow link and a strict per-station completion handshake.

The station ack is the gate the acquisition loop waits on: the next command is
only sent after the controller reports idle and the joints have stayed within
tolerance for a hold window, with one extra confirmation read after that.
"""

from __future__ import annotations

import json
import socket
from time import monotonic, sleep
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from viewpoint.core.types import FloatArray, Record


class RobotLinkError(RuntimeError):
    """The controller did not confirm the requested state."""


class Link:
    def __init__(self, host: str, port: int = 5001, timeout: float = 3.0) -> None:
        self.host, self.port, self.timeout = host, port, timeout
        self.socket: socket.socket | None = None

    def connect(self) -> None:
        self.socket = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.socket.settimeout(self.timeout)

    def close(self) -> None:
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def exchange(self, name: str) -> int | list[float]:
        if self.socket is None:
            raise RobotLinkError("Robot connection is closed")
        self.socket.sendall((name + "()\n").encode("ascii"))
        prefix = (name + ":").encode("ascii")
        reply = b""
        while len(reply) <= 4096:
            chunk = self.socket.recv(4096 - len(reply) + 1)
            if not chunk:
                raise RobotLinkError(f"incomplete {name} reply")
            reply += chunk
            payload = reply[len(prefix) :].strip() if reply.startswith(prefix) else b""
            if reply.startswith(prefix) and (
                payload.endswith(b"]")
                if name.endswith("angles") or name.endswith("coords")
                else payload in (b"0", b"1")
            ):
                value: int | list[float] = json.loads(payload)
                return value
        raise RobotLinkError(f"oversized {name} reply")

    def send(self, text: str) -> str:
        if self.socket is None:
            raise RobotLinkError("Robot connection is closed")
        self.socket.sendall(text.encode("ascii"))
        try:
            return self.socket.recv(4096).decode("ascii", "replace").strip()
        except TimeoutError:
            return "<no reply>"


def read_state(link: Link) -> Record:
    return {
        "enabled": link.exchange("state_check"),
        "moving": link.exchange("check_running"),
        "angles": np.array(link.exchange("get_angles"), dtype=np.float64),
        "tcp": np.array(link.exchange("get_coords"), dtype=np.float64),
    }


def command_station(
    link: Link,
    target: FloatArray,
    *,
    speed: int = 200,
    tolerance_deg: float = 0.1,
    hold_s: float = 0.5,
    timeout_s: float = 20.0,
    poll_s: float = 0.15,
    lower: FloatArray | None = None,
    upper: FloatArray | None = None,
    margin_deg: float | None = None,
) -> Record:
    """Send one joint target and return its completion ack.

    Raises :class:`RobotLinkError` when the robot is not enabled/idle, the target
    breaks the joint margin or the controller does not confirm the pose in time.
    Callers must not send the next command before this returns.
    """
    target = np.asarray(target, dtype=np.float64)
    if target.shape != (6,) or not np.isfinite(target).all():
        raise RobotLinkError("expected six finite joint angles")
    if speed < 100:
        raise RobotLinkError("speed below 100 crawls and piles up commands")
    if margin_deg is not None:
        if lower is None or upper is None:
            raise RobotLinkError("joint limits are required for the margin check")
        margin = np.minimum(target - np.asarray(lower), np.asarray(upper) - target)
        if margin.min() < margin_deg:
            raise RobotLinkError(f"target leaves only {margin.min():.1f} deg of joint margin")
    state = read_state(link)
    if state["enabled"] != 1 or state["moving"] != 0:
        raise RobotLinkError("robot must be enabled and idle before a station move")
    link.send("task_stop()\n")
    sleep(0.4)
    reply = link.send("set_angles(" + ",".join(f"{value:.3f}" for value in target) + f",{speed})\n")
    started = monotonic()
    deadline = started + timeout_s
    stable_since = None
    samples = 0
    while monotonic() < deadline:
        sleep(poll_s)
        angles = np.array(link.exchange("get_angles"), dtype=np.float64)
        moving = link.exchange("check_running")
        samples += 1
        error = float(np.max(np.abs(angles - target)))
        if moving == 0 and error <= tolerance_deg:
            stable_since = stable_since or monotonic()
            if monotonic() - stable_since >= hold_s:
                # Extra confirmation read: the gate the acquisition loop waits on.
                final = np.array(link.exchange("get_angles"), dtype=np.float64)
                final_moving = link.exchange("check_running")
                if final_moving == 0 and float(np.max(np.abs(final - target))) <= tolerance_deg:
                    tcp = link.exchange("get_coords")
                    if not isinstance(tcp, list):
                        raise RobotLinkError("Invalid TCP feedback")
                    return {
                        "target_deg": target.tolist(),
                        "achieved_deg": final.tolist(),
                        "error_deg": float(np.max(np.abs(final - target))),
                        "tcp_mm_deg": [float(value) for value in tcp],
                        "samples": samples,
                        "settle_s": monotonic() - started,
                        "reply": reply,
                    }
                stable_since = None
        else:
            stable_since = None
    link.send("task_stop()\n")
    raise RobotLinkError(f"station not confirmed within {timeout_s:.0f} s")
