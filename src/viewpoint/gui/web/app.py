"""HTTP interface for simulation and explicitly configured hardware services."""

from __future__ import annotations

import json
import logging
import math
import secrets
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Protocol
from urllib.parse import urlsplit

from ..providers import service

simulation = service("simulation")
logger = logging.getLogger(__name__)


class Snapshot(Protocol):
    def snapshot(self) -> dict[str, Any]: ...
    def image(self) -> bytes | None: ...


class LiveView(Snapshot, Protocol):
    source: object | None

    def move_camera(self, action: str, dx: float, dy: float) -> None: ...
    def close(self) -> None: ...


class SimulationService(Protocol):
    config: dict[str, Any]
    real: Snapshot | None

    def start(self, action: str, real: bool = False) -> None: ...
    def snapshot(self) -> dict[str, Any]: ...
    def image(self, name: str) -> bytes | None: ...
    def move_camera(self, action: str, dx: float, dy: float) -> None: ...
    def stop(self) -> None: ...
    def close(self) -> None: ...


class SimulationServer(ThreadingHTTPServer):
    token: str
    simulation: SimulationService
    twin: LiveView
    real_runner: Snapshot
    real_capture: object


class Handler(BaseHTTPRequestHandler):
    server: SimulationServer

    def log_message(self, format: str, *args: object) -> None:
        if (
            self.command == "GET"
            and urlsplit(self.path).path.startswith("/api/")
            and len(args) > 1
            and str(args[1]) == "200"
        ):
            return
        super().log_message(format, *args)

    def respond(self, status: int, content: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(content)

    def json_response(self, status: int, data: object) -> None:
        self.respond(status, json.dumps(data, allow_nan=False).encode(), "application/json")

    def do_GET(self) -> None:
        path = urlsplit(self.path).path
        if path == "/":
            page = Path(__file__).with_name("web.html").read_text(encoding="utf-8")
            self.respond(200, page.replace("__TOKEN__", self.server.token).encode(), "text/html; charset=utf-8")
        elif path in ("/api/state", "/api/v1/simulation"):
            state = self.server.simulation.snapshot()
            runner = getattr(self.server, "real_runner", None)
            state["real_run"] = (
                runner.snapshot()
                if runner is not None
                else {"busy": False, "status": "unavailable", "message": "Start with --pi-ssh and --robot-host"}
            )
            self.json_response(200, state)
        elif path == "/api/v1/telemetry":
            self.json_response(200, self.server.twin.snapshot())
        elif path == "/api/v1/live.jpg":
            image = self.server.twin.image()
            if image is None:
                self.json_response(404, {"error": "No live feedback image"})
            else:
                self.respond(200, image, "image/jpeg")
        elif path == "/api/v1/real-capture":
            capture = getattr(self.server, "real_capture", None)
            if capture is None:
                self.json_response(
                    200,
                    {
                        "configured": False,
                        "busy": False,
                        "message": "Start the server with --pi-ssh to enable real captures",
                    },
                )
            else:
                self.json_response(200, capture.status())
        elif path == "/api/v1/real-run.jpg":
            runner = getattr(self.server, "real_runner", None)
            image = None if runner is None else runner.image()
            if image is None:
                self.json_response(404, {"error": "No real acquisition yet"})
            else:
                self.respond(200, image, "image/jpeg")
        elif path == "/api/v1/real-capture.jpg":
            capture = getattr(self.server, "real_capture", None)
            image = None if capture is None else capture.image()
            if image is None:
                self.json_response(404, {"error": "No real capture yet"})
            else:
                self.respond(200, image, "image/jpeg")
        elif path in ("/api/scene.jpg", "/api/camera.jpg"):
            name = "scene" if path.endswith("scene.jpg") else "camera"
            image = self.server.simulation.image(name)
            if image is None:
                self.json_response(404, {"error": "Image not available"})
            else:
                self.respond(200, image, "image/jpeg")
        else:
            self.json_response(404, {"error": "Not found"})

    def do_POST(self) -> None:
        if not secrets.compare_digest(self.headers.get("X-Simulation-Token", ""), self.server.token):
            self.json_response(403, {"error": "Invalid simulation token"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length < 0 or length > 1024:
                raise ValueError("Invalid request length")
            data = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(data, dict):
                raise ValueError("Expected a JSON object")
            path = urlsplit(self.path).path
            if path == "/api/capture":
                self.server.simulation.start("capture")
            elif path == "/api/replay":
                self.server.simulation.start("replay")
            elif path == "/api/stop":
                self.server.simulation.stop()
            elif path == "/api/camera":
                self.server.simulation.move_camera(
                    data.get("action", ""), data.get("dx", math.nan), data.get("dy", math.nan)
                )
            elif path == "/api/v1/live-camera":
                self.server.twin.move_camera(data.get("action", ""), data.get("dx", math.nan), data.get("dy", math.nan))
            elif path == "/api/v1/real-run":
                self.server.simulation.start("capture", real=True)
            elif path == "/api/v1/real-capture":
                capture = getattr(self.server, "real_capture", None)
                if capture is None:
                    raise ValueError("Real captures need the server started with --pi-ssh")
                capture.start()
            else:
                self.json_response(404, {"error": "Not found"})
                return
            self.json_response(200, {"ok": True})
        except (ValueError, UnicodeDecodeError) as error:
            self.json_response(400, {"error": str(error)})


def _local_addresses() -> list[str]:
    """Every non-loopback IPv4 address this host currently has."""
    try:
        infos = socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
    except OSError:
        return []
    return sorted({str(info[4][0]) for info in infos if not str(info[4][0]).startswith("127.")})


def serve(
    *,
    config: str | Path | None = None,
    host: str = "127.0.0.1",
    port: int = 8765,
    speed: float = 4.0,
    robot_host: str | None = None,
    pi_ssh: str | None = None,
    pi_grab_script: str = "/home/pi/realsense_ws/src/pi_grab_color.py",
    real_speed: int = 400,
) -> int:
    if not 1 <= port <= 65535:
        raise ValueError("Port must be between 1 and 65535")
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("Speed must be positive and finite")
    server = SimulationServer((host, port), Handler)
    try:
        server.token = secrets.token_urlsafe(32)
        server.simulation = simulation.Simulation(config, speed)
        source = simulation.RoboFlowTelemetry(robot_host) if robot_host else None
        server.twin = simulation.LiveTwin(server.simulation.config, source)
        if pi_ssh:
            server.real_capture = simulation.RealCapture(pi_ssh, pi_grab_script)
        if pi_ssh and robot_host and server.twin.source is not None:
            server.real_runner = simulation.RealRunner(
                server.simulation.config, server.twin.source, pi_ssh, pi_grab_script, speed=real_speed
            )
            server.simulation.real = server.real_runner
        print(f"Simulation browser service: http://{host}:{port}", flush=True)
        if host in ("0.0.0.0", "::"):  # noqa: S104 - detect an explicit wildcard to display the LAN warning
            addresses = _local_addresses()
            for address in addresses:
                print(f"  reachable at http://{address}:{port}/", flush=True)
            if not addresses:
                print("  no non-loopback IPv4 address found", flush=True)
        if host not in ("127.0.0.1", "localhost", "::1"):
            print("LAN access enabled: only use this unauthenticated service on a trusted network.", flush=True)
        if robot_host:
            print(f"Read-only telemetry host candidates: {robot_host}", flush=True)
            print("Only one polling service per robot; each service holds one connection.", flush=True)
        if pi_ssh:
            print(f"Real camera capture enabled through ssh {pi_ssh} (one frame per click).", flush=True)
        server.serve_forever()
    finally:
        server.server_close()
        if hasattr(server, "twin"):
            server.twin.close()
        if hasattr(server, "simulation"):
            server.simulation.close()
    return 0
