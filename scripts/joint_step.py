"""Guarded single-joint step for the supervised L1 check.

Reads the controller, verifies enabled/idle, clears the queue, sends one
``set_angles`` command and waits for the arm to settle. Without ``--execute``
it only prints the plan. Any anomaly triggers ``task_stop``.

    python scripts/joint_step.py --joint 1 --delta 2 --speed 200 --execute
"""

import argparse
import json
import socket
import sys
from pathlib import Path
from time import monotonic, sleep

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from viewpoint_sim.config import ROOT as PACKAGE_ROOT, load_config  # noqa: E402
from viewpoint_sim.kinematics import Kinematics  # noqa: E402

READ_NAMES = ("state_check", "check_running", "get_angles", "get_coords")


class Link:
    def __init__(self, host, port=5001, timeout=3.0):
        self.host, self.port, self.timeout = host, port, timeout
        self.socket = None

    def connect(self):
        self.socket = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.socket.settimeout(self.timeout)

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def exchange(self, name):
        self.socket.sendall((name + "()\n").encode("ascii"))
        prefix = (name + ":").encode("ascii")
        reply = b""
        while len(reply) <= 4096:
            chunk = self.socket.recv(4096 - len(reply) + 1)
            if not chunk:
                raise RuntimeError(f"incomplete {name} reply")
            reply += chunk
            payload = reply[len(prefix):].strip() if reply.startswith(prefix) else b""
            if reply.startswith(prefix) and (payload.endswith(b"]") if name.endswith("angles") or name.endswith("coords")
                                             else payload in (b"0", b"1")):
                return json.loads(payload)
        raise RuntimeError(f"oversized {name} reply")

    def send(self, text):
        self.socket.sendall(text.encode("ascii"))
        try:
            return self.socket.recv(4096).decode("ascii", "replace").strip()
        except socket.timeout:
            return "<no reply>"

    def state(self):
        return {
            "enabled": self.exchange("state_check"),
            "moving": self.exchange("check_running"),
            "angles": self.exchange("get_angles"),
            "coords": self.exchange("get_coords"),
        }


def joint_margin(cfg):
    kin = Kinematics(PACKAGE_ROOT / cfg["robot"]["urdf"], cfg["robot"]["flange_link"],
                     cfg["robot"]["base_position_B_m"])
    return kin.lower, kin.upper


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="10.12.94.245")
    parser.add_argument("--joint", type=int, required=True, choices=range(1, 7))
    parser.add_argument("--delta", type=float, required=True, help="degrees, relative to the current pose")
    parser.add_argument("--speed", type=int, default=200)
    parser.add_argument("--margin-deg", type=float, default=8.0,
                        help="abort if the target leaves less than this margin to a joint limit")
    parser.add_argument("--settle-deg", type=float, default=0.1)
    parser.add_argument("--settle-hold", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=12.0)
    parser.add_argument("--execute", action="store_true", help="actually send set_angles")
    args = parser.parse_args(argv)
    if not 0 < args.speed <= 6000:
        parser.error("speed must be in (0, 6000]")
    if args.speed < 100:
        parser.error("speed below 100 crawls and piles up commands; use >= 100")

    cfg = load_config()
    lower, upper = joint_margin(cfg)
    link = Link(args.host)
    link.connect()
    stopped = False
    try:
        state = link.state()
        print(f"before: enabled={state['enabled']} moving={state['moving']} "
              f"angles={np.round(state['angles'], 3).tolist()}")
        if state["enabled"] != 1 or state["moving"] != 0:
            print("ABORT: robot must be enabled and idle")
            return 2
        current = np.array(state["angles"], dtype=float)
        target = current.copy()
        target[args.joint - 1] += args.delta
        low_deg, high_deg = np.degrees(lower), np.degrees(upper)
        margin = np.minimum(target - low_deg, high_deg - target)
        print(f"target: {np.round(target, 3).tolist()}  min joint margin {margin.min():.1f} deg")
        if margin.min() < args.margin_deg:
            print("ABORT: target leaves less than the required joint margin")
            return 2
        if not args.execute:
            print("dry-run: no command sent (add --execute)")
            return 0
        reply = link.send("task_stop()\n")
        print(f"task_stop reply: {reply!r}")
        sleep(0.6)
        current = np.array(link.exchange("get_angles"), dtype=float)
        target = current.copy()
        target[args.joint - 1] += args.delta
        command = "set_angles(" + ",".join(f"{value:.3f}" for value in target) + f",{args.speed})\n"
        print(f"send: {command.strip()}")
        reply = link.send(command)
        print(f"set_angles reply: {reply!r}")
        deadline = monotonic() + args.timeout
        stable_since = None
        while monotonic() < deadline:
            sleep(0.15)
            angles = np.array(link.exchange("get_angles"), dtype=float)
            moving = link.exchange("check_running")
            error = float(np.max(np.abs(angles - target)))
            if not moving and error <= args.settle_deg:
                stable_since = stable_since or monotonic()
                if monotonic() - stable_since >= args.settle_hold:
                    print(f"arrived: error {error:.3f} deg, angles {np.round(angles, 3).tolist()}")
                    print(f"tcp: {np.round(link.exchange('get_coords'), 2).tolist()}")
                    return 0
            else:
                stable_since = None
        print("ABORT: settle timeout; sending task_stop")
        stopped = True
        print(f"task_stop reply: {link.send('task_stop()\n')!r}")
        return 1
    except Exception as error:  # noqa: BLE001
        print(f"ERROR: {error}")
        if not stopped:
            try:
                print(f"task_stop reply: {link.send('task_stop()\n')!r}")
            except Exception:  # noqa: BLE001
                pass
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
