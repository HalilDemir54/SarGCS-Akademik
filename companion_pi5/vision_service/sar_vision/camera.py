"""Camera backends for Raspberry Pi 5 (Picamera2 manual infinity focus) + OpenCV/Mock."""

from __future__ import annotations

import io
import time
from dataclasses import dataclass
from typing import Any


@dataclass(slots=True)
class CapturedFrame:
    frame_rgb: Any  # numpy ndarray (H, W, 3) when OpenCV/Picamera2 active, or None in pure mock
    jpeg_bytes: bytes
    mono_s: float
    wall_ms: int
    width: int
    height: int


def encode_rgb_to_jpeg(frame_rgb: Any, quality: int = 82) -> bytes:
    """Encodes an RGB numpy array to JPEG via OpenCV or Pillow."""
    try:
        import cv2  # type: ignore

        bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if ok:
            return bytes(buf.tobytes())
    except ImportError:
        pass
    from PIL import Image  # type: ignore

    buf_io = io.BytesIO()
    Image.fromarray(frame_rgb).save(buf_io, format="JPEG", quality=quality)
    return buf_io.getvalue()


class Picamera2Source:
    """Raspberry Pi Camera Module 3 Wide (720p) with manual infinity focus lock.

    Enforces AfMode=Manual (0) and LensPosition=0.0 to eliminate vibration-induced
    VCM autofocus hunting in flight.
    """

    def __init__(self, width: int = 1280, height: int = 720, jpeg_quality: int = 82) -> None:
        self.width = width
        self.height = height
        self.jpeg_quality = jpeg_quality
        self._picam: Any = None

    def open(self) -> None:
        from picamera2 import Picamera2  # type: ignore

        picam = Picamera2()
        cfg = picam.create_video_configuration(
            main={"size": (self.width, self.height), "format": "RGB888"}
        )
        picam.configure(cfg)
        picam.start()
        # Lock focus to manual infinity to prevent vibration blur on Pi Cam Module 3 Wide
        try:
            from libcamera import controls  # type: ignore

            picam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": 0.0})
        except Exception:
            picam.set_controls({"AfMode": 0, "LensPosition": 0.0})
        self._picam = picam

    def read(self) -> CapturedFrame:
        assert self._picam is not None
        frame = self._picam.capture_array("main")
        mono = time.monotonic()
        wall = int(time.time() * 1000)
        jpeg = encode_rgb_to_jpeg(frame, self.jpeg_quality)
        return CapturedFrame(frame, jpeg, mono, wall, self.width, self.height)

    def close(self) -> None:
        if self._picam is not None:
            self._picam.stop()
            self._picam.close()
            self._picam = None


class OpenCvSource:
    """OpenCV video file or USB webcam source for bench/SITL testing."""

    def __init__(self, source: str | int = 0, width: int = 1280, height: int = 720, jpeg_quality: int = 82) -> None:
        self.source = source
        self.width = width
        self.height = height
        self.jpeg_quality = jpeg_quality
        self._cap: Any = None

    def open(self) -> None:
        import cv2  # type: ignore

        cap = cv2.VideoCapture(self.source)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if not cap.isOpened():
            raise RuntimeError(f"Failed to open OpenCV video source: {self.source!r}")
        self._cap = cap

    def read(self) -> CapturedFrame | None:
        import cv2  # type: ignore

        assert self._cap is not None
        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            return None
        mono = time.monotonic()
        wall = int(time.time() * 1000)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        ok_enc, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(self.jpeg_quality)])
        jpeg = bytes(buf.tobytes()) if ok_enc else b""
        h, w = rgb.shape[:2]
        return CapturedFrame(rgb, jpeg, mono, wall, w, h)

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


class MockCameraSource:
    """Zero-dependency synthetic JPEG camera source for CI and hardware-free E2E tests."""

    # Minimal valid 1x1 JPEG
    _MINIMAL_JPEG = bytes.fromhex(
        "ffd8ffe000104a46494600010101004800480000ffdb004300080606070605080707070909080a0c140d0c0b0b0c1912130f"
        "141d1a1f1e1d1a1c1c20242e2720222c231c1c2837292c30313434341f27393d38323c2e333432ffc0000b08000100010101"
        "1100ffc40014000100000000000000000000000000000009ffc40014100100000000000000000000000000000000ffda0008"
        "010100003f00d2cf20ffd9"
    )

    def __init__(self, width: int = 1280, height: int = 720, fps: float = 15.0) -> None:
        self.width = width
        self.height = height
        self.fps = fps

    def open(self) -> None:
        pass

    def read(self) -> CapturedFrame:
        return CapturedFrame(
            frame_rgb=None,
            jpeg_bytes=self._MINIMAL_JPEG,
            mono_s=time.monotonic(),
            wall_ms=int(time.time() * 1000),
            width=self.width,
            height=self.height,
        )

    def close(self) -> None:
        pass
