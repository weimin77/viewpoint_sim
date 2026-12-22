"""Capture real D405 frames through the Raspberry Pi on demand.

No video stream: each request runs the grab script over SSH, pulls the PNG back
and keeps a JPEG. ``RemoteCapture`` is the small transport used both by the
single-frame button and by the serial real-acquisition runner.
"""

from __future__ import annotations

import logging
import re
import shutil
import subprocess
import threading
from datetime import UTC, datetime
from pathlib import Path
from typing import TYPE_CHECKING

from PIL import Image

if TYPE_CHECKING:
    from viewpoint.core.types import Record

logger = logging.getLogger(__name__)


class RemoteCapture:
    def __init__(
        self,
        ssh: str,
        script: str,
        remote_dir: str,
        output: str | Path,
        *,
        timeout: float = 60.0,
        jpeg_quality: int = 88,
    ) -> None:
        self.ssh = ssh
        self.script = script
        self.remote_dir = remote_dir
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.timeout = timeout
        self.jpeg_quality = jpeg_quality

    def grab(self, tag: str) -> Path:
        if not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]*", tag):
            raise ValueError("Invalid capture ID")
        if not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.@-]*", self.ssh):
            raise ValueError("Invalid SSH destination")
        for path in (self.script, self.remote_dir):
            if not re.fullmatch(r"(?:~/)?[a-zA-Z0-9_./][a-zA-Z0-9_./-]*", path):
                raise ValueError("Invalid remote capture path")
        ssh = shutil.which("ssh")
        scp = shutil.which("scp")
        if not ssh or not scp:
            raise FileNotFoundError("Remote capture requires ssh and scp")
        command = f"python3 {self.script} --tag {tag} --out {self.remote_dir}"
        subprocess.run(  # noqa: S603 - validated arguments passed directly to OpenSSH
            [ssh, self.ssh, command], check=True, capture_output=True, text=True, timeout=self.timeout
        )
        png = self.output / f"{tag}.png"
        subprocess.run(  # noqa: S603 - validated arguments passed directly to OpenSSH
            [scp, "-q", f"{self.ssh}:{self.remote_dir}/{tag}.png", str(png)], check=True, timeout=self.timeout
        )
        return png

    def grab_jpeg(self, tag: str) -> Path:
        png = self.grab(tag)
        jpeg = png.with_suffix(".jpg")
        with Image.open(png) as image:
            image.convert("RGB").save(jpeg, quality=self.jpeg_quality)
        return jpeg


class RealCapture:
    def __init__(
        self,
        ssh: str,
        script: str,
        *,
        remote_dir: str = "~/realsense_ws/data/handeye_fk",
        output: str | Path = "outputs/real_capture",
        timeout: float = 60.0,
        jpeg_quality: int = 88,
    ) -> None:
        self.remote = RemoteCapture(ssh, script, remote_dir, output, timeout=timeout, jpeg_quality=jpeg_quality)
        self._lock = threading.Lock()
        self._busy = False
        self._frame: bytes | None = None
        self._status = {
            "configured": True,
            "busy": False,
            "ok": None,
            "message": "Ready",
            "captured_utc": None,
            "image": None,
        }

    def status(self) -> Record:
        with self._lock:
            return dict(self._status)

    def image(self) -> bytes | None:
        with self._lock:
            return self._frame

    def set_frame(self, data: bytes) -> None:
        """Publish a frame captured by the serial runner."""
        with self._lock:
            self._frame = data

    def start(self) -> None:
        with self._lock:
            if self._busy:
                raise ValueError("A real capture is already running")
            self._busy = True
            self._status.update(busy=True, ok=None, message="Capturing one frame")
        threading.Thread(target=self._run, name="real-capture", daemon=True).start()

    def _run(self) -> None:
        try:
            tag = "web_" + datetime.now().strftime("%Y%m%d_%H%M%S")
            jpeg = self.remote.grab_jpeg(tag)
            data = jpeg.read_bytes()
            with self._lock:
                self._frame = data
                self._status.update(
                    ok=True,
                    message=f"Captured {tag}",
                    captured_utc=datetime.now(UTC).isoformat(),
                    image=str(jpeg),
                )
        except Exception as error:
            logger.exception("Real capture failed")
            with self._lock:
                self._status.update(ok=False, message=f"Capture failed: {error}")
        finally:
            with self._lock:
                self._busy = False
                self._status["busy"] = False
