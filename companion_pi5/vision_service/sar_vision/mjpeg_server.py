"""Zero-dependency adaptive HTTP MJPEG live preview server for Raspberry Pi 5 camera feed.

Serves:
  - GET /stream.mjpg   (multipart/x-mixed-replace; boundary=frame, adaptive FPS & JPEG quality)
  - GET /snapshot.jpg  (latest JPEG frame)
  - GET /status        (JSON telemetry: effective fps/quality, clients, ewma_send_ms, extra status)
  - GET /config        (live query-param tuning: ?fps=25&quality=75&adaptive=1)
"""

from __future__ import annotations

import io
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse


class _SharedFrameBuffer:
    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._jpeg: bytes = b""
        self._seq: int = 0

    def update(self, jpeg_bytes: bytes) -> None:
        if not jpeg_bytes:
            return
        with self._cond:
            self._jpeg = jpeg_bytes
            self._seq += 1
            self._cond.notify_all()

    def latest(self) -> tuple[bytes, int]:
        with self._cond:
            return self._jpeg, self._seq

    def wait_next(self, last_seq: int, timeout_s: float = 1.0) -> tuple[bytes, int]:
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout=timeout_s)
            return self._jpeg, self._seq


def _recompress_jpeg(jpeg_bytes: bytes, quality: int) -> bytes:
    """Best-effort JPEG recompression using Pillow; falls back to raw bytes if unavailable."""
    try:
        from PIL import Image

        with Image.open(io.BytesIO(jpeg_bytes)) as img:
            out = io.BytesIO()
            img.save(out, format="JPEG", quality=int(quality))
            return out.getvalue()
    except Exception:
        return jpeg_bytes


class MjpegStreamServer:
    """Adaptive HTTP MJPEG streamer targeting 720p @ 20-30 FPS with automatic congestion backoff."""

    def __init__(
        self,
        bind_host: str = "0.0.0.0",
        bind_port: int = 8080,
        max_fps: float = 25.0,
        min_fps: float = 6.0,
        jpeg_quality: int = 75,
        min_quality: int = 45,
        adaptive: bool = True,
        status_provider: Callable[[], dict[str, Any]] | None = None,
    ) -> None:
        self.bind_host = bind_host
        self.bind_port = int(bind_port)
        self._buf = _SharedFrameBuffer()
        self._lock = threading.Lock()
        self._status_provider = status_provider

        self._target_fps = max(1.0, min(30.0, float(max_fps)))
        self._min_fps = max(1.0, min(self._target_fps, float(min_fps)))
        self._effective_fps = self._target_fps

        self._target_quality = max(30, min(95, int(jpeg_quality)))
        self._min_quality = max(30, min(self._target_quality, int(min_quality)))
        self._effective_quality = self._target_quality

        self._adaptive = bool(adaptive)
        self._active_clients = 0
        self._ewma_send_ms = 0.0
        self._fast_streak = 0

        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    @property
    def port(self) -> int:
        return self._httpd.server_address[1] if self._httpd is not None else self.bind_port

    def update_frame(self, jpeg_bytes: bytes) -> None:
        self._buf.update(jpeg_bytes)

    def set_stream_config(
        self,
        fps: float | None = None,
        quality: int | None = None,
        adaptive: bool | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if fps is not None:
                clamped_fps = max(1.0, min(30.0, float(fps)))
                self._target_fps = clamped_fps
                if self._min_fps > self._target_fps:
                    self._min_fps = self._target_fps
                self._effective_fps = clamped_fps
            if quality is not None:
                clamped_q = max(30, min(95, int(quality)))
                self._target_quality = clamped_q
                if self._min_quality > self._target_quality:
                    self._min_quality = self._target_quality
                self._effective_quality = clamped_q
            if adaptive is not None:
                self._adaptive = bool(adaptive)
                if not self._adaptive:
                    self._effective_fps = self._target_fps
                    self._effective_quality = self._target_quality
            self._fast_streak = 0
        return self.get_status()

    def record_send_time(self, send_ms: float) -> None:
        """Updates EWMA send latency and adapts effective FPS/quality if adaptive mode is enabled."""
        ms = max(0.0, float(send_ms))
        with self._lock:
            if self._ewma_send_ms <= 0.0:
                self._ewma_send_ms = ms
            else:
                self._ewma_send_ms = 0.7 * self._ewma_send_ms + 0.3 * ms

            if not self._adaptive:
                return

            slow_threshold_ms = max(60.0, 1200.0 / max(1.0, self._effective_fps))
            if ms > slow_threshold_ms:
                self._fast_streak = 0
                self._effective_fps = max(self._min_fps, self._effective_fps * 0.8)
                self._effective_quality = max(self._min_quality, self._effective_quality - 8)
            elif self._ewma_send_ms < 25.0:
                self._fast_streak += 1
                if self._fast_streak >= 3:
                    self._fast_streak = 0
                    self._effective_fps = min(self._target_fps, self._effective_fps + 2.0)
                    self._effective_quality = min(self._target_quality, self._effective_quality + 5)
            else:
                self._fast_streak = 0

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            data: dict[str, Any] = {
                "target_fps": round(self._target_fps, 2),
                "effective_fps": round(self._effective_fps, 2),
                "min_fps": round(self._min_fps, 2),
                "target_quality": self._target_quality,
                "effective_quality": self._effective_quality,
                "min_quality": self._min_quality,
                "adaptive": self._adaptive,
                "active_clients": self._active_clients,
                "ewma_send_ms": round(self._ewma_send_ms, 2),
            }
        if self._status_provider is not None:
            try:
                extra = self._status_provider()
                if isinstance(extra, dict):
                    data.update(extra)
            except Exception:
                pass
        return data

    def _current_tx_params(self) -> tuple[float, int]:
        with self._lock:
            return 1.0 / max(1.0, self._effective_fps), self._effective_quality

    def _adjust_clients(self, delta: int) -> None:
        with self._lock:
            self._active_clients = max(0, self._active_clients + delta)

    def start(self) -> None:
        if self._httpd is not None:
            return
        self._stop.clear()
        owner = self
        buf = self._buf
        stop_ev = self._stop

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: object) -> None:  # noqa: A002
                return  # Keep stdout clean

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:  # noqa: N802
                parsed = urlparse(self.path)
                path = parsed.path

                if path == "/status":
                    self._send_json(200, owner.get_status())
                    return

                if path == "/config":
                    qs = parse_qs(parsed.query)
                    try:
                        fps_val = float(qs["fps"][0]) if "fps" in qs else None
                        q_val = int(qs["quality"][0]) if "quality" in qs else None
                        ad_val: bool | None = None
                        if "adaptive" in qs:
                            raw_ad = qs["adaptive"][0].strip().lower()
                            ad_val = raw_ad in ("1", "true", "yes", "on")
                    except ValueError as exc:
                        self._send_json(400, {"error": f"invalid parameter: {exc}"})
                        return
                    self._send_json(200, owner.set_stream_config(fps=fps_val, quality=q_val, adaptive=ad_val))
                    return

                if path == "/snapshot.jpg":
                    jpeg, _ = buf.latest()
                    if not jpeg:
                        self.send_response(503)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpeg)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(jpeg)
                    return

                if path in ("/stream.mjpg", "/"):
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                    self.send_header("Pragma", "no-cache")
                    self.end_headers()
                    owner._adjust_clients(1)
                    last_seq = -1
                    last_tx = 0.0
                    try:
                        while not stop_ev.is_set():
                            jpeg, seq = buf.wait_next(last_seq, timeout_s=0.5)
                            if not jpeg or seq == last_seq:
                                continue
                            min_dt, eff_q = owner._current_tx_params()
                            now = time.monotonic()
                            wait_s = min_dt - (now - last_tx)
                            if wait_s > 0:
                                time.sleep(wait_s)
                            tx_jpeg = _recompress_jpeg(jpeg, eff_q) if eff_q <= 85 else jpeg
                            header = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(tx_jpeg)}\r\n\r\n".encode("ascii")
                            )
                            t_tx0 = time.monotonic()
                            self.wfile.write(header + tx_jpeg + b"\r\n")
                            self.wfile.flush()
                            t_tx1 = time.monotonic()
                            owner.record_send_time((t_tx1 - t_tx0) * 1000.0)
                            last_seq = seq
                            last_tx = t_tx1
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        return
                    finally:
                        owner._adjust_clients(-1)
                    return

                self.send_response(404)
                self.end_headers()

        self._httpd = ThreadingHTTPServer((self.bind_host, self.bind_port), Handler)
        self._httpd.daemon_threads = True
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="mjpeg_srv", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
