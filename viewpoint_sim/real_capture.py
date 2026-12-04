"""On-demand capture of one real D405 frame through the Raspberry Pi.

No video stream: a click runs the grab script over SSH, pulls the PNG back and
keeps a JPEG for the web page. Only one capture runs at a time.
"""

from datetime import datetime, timezone
import logging
from pathlib import Path
import subprocess
import threading

from PIL import Image

logger = logging.getLogger(__name__)


class RealCapture:
    def __init__(self, ssh, script, *, remote_dir="~/realsense_ws/data/handeye_fk",
                 output="outputs/real_capture", timeout=60.0, jpeg_quality=88):
        self.ssh = ssh
        self.script = script
        self.remote_dir = remote_dir
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.timeout = timeout
        self.jpeg_quality = jpeg_quality
        self._lock = threading.Lock()
        self._busy = False
        self._frame = None
        self._status = {"configured": True, "busy": False, "ok": None, "message": "Ready",
                        "captured_utc": None, "image": None}

    def status(self):
        with self._lock:
            return dict(self._status)

    def image(self):
        with self._lock:
            return self._frame

    def start(self):
        with self._lock:
            if self._busy:
                raise ValueError("A real capture is already running")
            self._busy = True
            self._status.update(busy=True, ok=None, message="Capturing one frame")
        threading.Thread(target=self._run, name="real-capture", daemon=True).start()

    def _run(self):
        try:
            tag = "web_" + datetime.now().strftime("%Y%m%d_%H%M%S")
            command = (f"python3 {self.script} --tag {tag} --out {self.remote_dir}")
            subprocess.run(["ssh", self.ssh, command], check=True, capture_output=True,
                           text=True, timeout=self.timeout)
            local_png = self.output / f"{tag}.png"
            subprocess.run(["scp", "-q", f"{self.ssh}:{self.remote_dir}/{tag}.png", str(local_png)],
                           check=True, timeout=self.timeout)
            jpeg_path = local_png.with_suffix(".jpg")
            with Image.open(local_png) as image:
                image.convert("RGB").save(jpeg_path, quality=self.jpeg_quality)
            data = jpeg_path.read_bytes()
            with self._lock:
                self._frame = data
                self._status.update(ok=True, message=f"Captured {tag}",
                                    captured_utc=datetime.now(timezone.utc).isoformat(),
                                    image=str(jpeg_path))
        except Exception as error:  # noqa: BLE001
            logger.exception("Real capture failed")
            with self._lock:
                self._status.update(ok=False, message=f"Capture failed: {error}")
        finally:
            with self._lock:
                self._busy = False
                self._status["busy"] = False
