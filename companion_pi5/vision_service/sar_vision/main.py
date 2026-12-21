"""Main Raspberry Pi 5 SAR Vision & Store-and-Forward Service entry point."""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
import uuid
from pathlib import Path
from typing import Any

from sar_vision.camera import MockCameraSource, OpenCvSource, Picamera2Source
from sar_vision.detector import MockPersonDetector, TemporalConfirmationFilter, Yolo11PersonDetector
from sar_vision.geo import CameraIntrinsics, CameraMount, SpatialDeduplicator, VehiclePose, project_bbox_to_wgs84
from sar_vision.mavlink_rx import MavlinkTelemetryReceiver
from sar_vision.mjpeg_server import MjpegStreamServer
from sar_vision.protocol import sha256_hex
from sar_vision.store import StoreAndForwardQueue
from sar_vision.sync_client import RuntimeState, SarTcpSyncClient


def load_config(path: str | None) -> dict[str, Any]:
    defaults: dict[str, Any] = {
        "gcs_host": "127.0.0.1",
        "gcs_hosts": [],
        "gcs_port": 14560,
        "mavlink_udp_host": "127.0.0.1",
        "mavlink_udp_port": 14540,
        "db_path": "data/pi5_vision_queue.sqlite",
        "camera_backend": "picamera2",  # picamera2 | opencv | mock
        "camera_source": 0,
        "width": 1280,
        "height": 720,
        "hfov_deg": 102.0,
        "vfov_deg": 67.0,
        "jpeg_quality": 82,
        "detector_backend": "yolo11",  # yolo11 | mock
        "model_name": "yolo11n.pt",
        "conf_threshold": 0.45,
        "min_consecutive_frames": 3,
        "dedup_radius_m": 5.0,
        "geo_mode": "attitude_compensated",
        "mjpeg_enabled": True,
        "mjpeg_port": 8080,
        "mjpeg_max_fps": 25.0,
        "mjpeg_min_fps": 6.0,
        "mjpeg_jpeg_quality": 75,
        "mjpeg_min_quality": 45,
        "mjpeg_adaptive": True,
        "camera_mount": {
            "pitch_deg": -75.0,
            "roll_deg": 0.0,
            "yaw_deg": 0.0,
            "frame": "body_fixed",
        },
        "fallback_pose": {
            "lat_deg": 40.905125,
            "lon_deg": 29.277744,
            "rel_alt_m": 25.0,
            "yaw_deg": 0.0,
        },
    }
    if path and Path(path).exists():
        with open(path, "r", encoding="utf-8") as f:
            user_cfg = json.load(f)
        defaults.update(user_cfg)
    return defaults


class SarVisionService:
    """Orchestrates camera capture, YOLO11 inference, geo-projection, SQLite queue & TCP sync."""

    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = cfg
        mount_cfg = cfg.get("camera_mount", {})
        self.state = RuntimeState(
            active_model=str(cfg["model_name"]),
            dedup_radius_m=float(cfg["dedup_radius_m"]),
            geo_mode=str(cfg["geo_mode"]),
            camera_mount=CameraMount(
                pitch_deg=float(mount_cfg.get("pitch_deg", -75.0)),
                roll_deg=float(mount_cfg.get("roll_deg", 0.0)),
                yaw_deg=float(mount_cfg.get("yaw_deg", 0.0)),
                frame=str(mount_cfg.get("frame", "body_fixed")),
            ),
        )
        self.intrinsics = CameraIntrinsics(
            width_px=int(cfg["width"]),
            height_px=int(cfg["height"]),
            hfov_deg=float(cfg["hfov_deg"]),
            vfov_deg=float(cfg["vfov_deg"]),
        )
        self.dedup = SpatialDeduplicator(self.state.dedup_radius_m)
        self.temporal = TemporalConfirmationFilter(min_consecutive=int(cfg["min_consecutive_frames"]))
        self.queue = StoreAndForwardQueue(cfg["db_path"])
        self.mavlink = MavlinkTelemetryReceiver(cfg["mavlink_udp_host"], int(cfg["mavlink_udp_port"]))
        gcs_hosts_cfg = cfg.get("gcs_hosts")
        gcs_hosts_list = [str(h) for h in gcs_hosts_cfg] if isinstance(gcs_hosts_cfg, list) else None
        self.sync = SarTcpSyncClient(
            cfg["gcs_host"],
            int(cfg["gcs_port"]),
            self.queue,
            self.state,
            on_command=self._handle_vision_cmd,
            gcs_hosts=gcs_hosts_list,
        )
        self.mjpeg: MjpegStreamServer | None = None
        if bool(cfg.get("mjpeg_enabled", True)):
            self.mjpeg = MjpegStreamServer(
                bind_host="0.0.0.0",
                bind_port=int(cfg.get("mjpeg_port", 8080)),
                max_fps=float(cfg.get("mjpeg_max_fps", 25.0)),
                min_fps=float(cfg.get("mjpeg_min_fps", 6.0)),
                jpeg_quality=int(cfg.get("mjpeg_jpeg_quality", 75)),
                min_quality=int(cfg.get("mjpeg_min_quality", 45)),
                adaptive=bool(cfg.get("mjpeg_adaptive", True)),
                status_provider=lambda: {
                    "active_gcs_host": self.sync.active_gcs_host,
                    "gcs_connected": self.sync.is_connected,
                    "fps": round(self.state.fps, 2),
                    "unsynced_count": self.queue.unsynced_count(),
                    "mavlink_ok": self.state.mavlink_ok,
                },
            )

        cam_kind = str(cfg["camera_backend"]).lower()
        if cam_kind == "picamera2":
            self.camera = Picamera2Source(self.intrinsics.width_px, self.intrinsics.height_px, int(cfg["jpeg_quality"]))
        elif cam_kind == "opencv":
            self.camera = OpenCvSource(cfg["camera_source"], self.intrinsics.width_px, self.intrinsics.height_px, int(cfg["jpeg_quality"]))
        else:
            self.camera = MockCameraSource(self.intrinsics.width_px, self.intrinsics.height_px)

        det_kind = str(cfg["detector_backend"]).lower()
        if det_kind == "yolo11":
            self.detector = Yolo11PersonDetector(self.state.active_model, float(cfg["conf_threshold"]))
        else:
            self.detector = MockPersonDetector()

        self._running = False

    def _handle_vision_cmd(self, action: str, params: dict[str, Any]) -> tuple[bool, str]:
        act = action.upper()
        if act == "SET_DEDUP_RADIUS":
            r = float(params.get("radius_m", self.state.dedup_radius_m))
            if r < 0.5 or r > 100.0:
                return False, "dedup_radius_m out of range [0.5, 100]"
            self.state.dedup_radius_m = r
            self.dedup.radius_m = r
            return True, f"dedup_radius_m={r:.1f}"
        if act == "SET_GEO_MODE":
            mode = str(params.get("geo_mode", ""))
            if mode not in ("level_vehicle", "attitude_compensated"):
                return False, f"invalid geo_mode: {mode}"
            self.state.geo_mode = mode
            return True, f"geo_mode={mode}"
        if act == "SET_CAMERA_MOUNT":
            self.state.camera_mount = CameraMount(
                pitch_deg=float(params.get("pitch_deg", self.state.camera_mount.pitch_deg)),
                roll_deg=float(params.get("roll_deg", self.state.camera_mount.roll_deg)),
                yaw_deg=float(params.get("yaw_deg", self.state.camera_mount.yaw_deg)),
                frame=str(params.get("frame", self.state.camera_mount.frame)),
            )
            return True, "camera_mount updated"
        if act == "SET_MODEL":
            model = str(params.get("model_name", "")).strip()
            if not model:
                return False, "missing model_name"
            try:
                self.detector.load(model)
                self.state.active_model = model
                return True, f"active_model={model}"
            except Exception as exc:
                return False, f"model load failed: {exc}"
        if act == "PAUSE":
            self.state.paused = True
            return True, "paused"
        if act == "RESUME":
            self.state.paused = False
            return True, "resumed"
        if act == "SET_STREAM_CONFIG":
            if self.mjpeg is None:
                return False, "mjpeg server disabled"
            try:
                fps = float(params["fps"]) if "fps" in params else None
                quality = int(params["quality"]) if "quality" in params else None
                adaptive = bool(params["adaptive"]) if "adaptive" in params else None
            except (TypeError, ValueError) as exc:
                return False, f"invalid stream config: {exc}"
            st = self.mjpeg.set_stream_config(fps=fps, quality=quality, adaptive=adaptive)
            return True, f"fps={st['target_fps']} q={st['target_quality']} adaptive={st['adaptive']}"
        if act == "CAPTURE_NOW":
            self.state.capture_now_flag = True
            return True, "capture scheduled"
        return False, f"unknown action: {action}"

    def step_once(self) -> int:
        """Executes one capture -> detect -> geo -> store cycle. Returns queued detection count."""
        frame = self.camera.read()
        if frame is None:
            return 0
        self.state.camera_ok = True
        self.state.mavlink_ok = self.mavlink.poses.is_fresh()
        if self.mjpeg is not None and frame.jpeg_bytes:
            self.mjpeg.update_frame(frame.jpeg_bytes)

        if self.state.paused and not self.state.capture_now_flag:
            return 0

        raw_dets = self.detector.detect(frame.frame_rgb, frame.width, frame.height)
        confirmed = self.temporal.update(raw_dets)

        force_capture = self.state.capture_now_flag
        self.state.capture_now_flag = False
        if force_capture and not confirmed:
            # Manual operator capture even without confirmed person track
            confirmed = raw_dets[:1] if raw_dets else []

        pose = self.mavlink.poses.interpolate(frame.mono_s)
        if pose is None:
            fb = self.cfg["fallback_pose"]
            pose = VehiclePose(
                lat_deg=float(fb["lat_deg"]),
                lon_deg=float(fb["lon_deg"]),
                rel_alt_m=float(fb["rel_alt_m"]),
                yaw_deg=float(fb["yaw_deg"]),
            )

        enqueued = 0
        for det in confirmed:
            target = project_bbox_to_wgs84(
                det.bbox_norm,
                pose,
                self.state.camera_mount,
                self.intrinsics,
                self.state.geo_mode,
            )
            if target is not None and not force_capture:
                if not self.dedup.register(target[0], target[1]):
                    continue

            ev_uuid = str(uuid.uuid4())
            header = {
                "event_uuid": ev_uuid,
                "track_id": det.track_id,
                "ts_capture_ms": frame.wall_ms,
                "ts_send_ms": frame.wall_ms,
                "vehicle_lat": pose.lat_deg,
                "vehicle_lon": pose.lon_deg,
                "rel_alt_m": pose.rel_alt_m,
                "yaw_deg": pose.yaw_deg,
                "roll_deg": pose.roll_deg,
                "pitch_deg": pose.pitch_deg,
                "camera_mount": self.state.camera_mount.to_dict(),
                "confidence": round(det.confidence, 4),
                "bbox_norm": [round(v, 5) for v in det.bbox_norm],
                "geo_mode": self.state.geo_mode,
                "model_name": self.state.active_model,
                "jpeg_size": len(frame.jpeg_bytes),
                "payload_sha256": sha256_hex(frame.jpeg_bytes),
            }
            if target is not None:
                header["target_lat"] = target[0]
                header["target_lon"] = target[1]
            if self.queue.enqueue(ev_uuid, header, frame.jpeg_bytes):
                enqueued += 1
        return enqueued

    def run(self) -> None:
        self._running = True
        self.camera.open()
        self.mavlink.start()
        self.sync.start()
        if self.mjpeg is not None:
            self.mjpeg.start()
        frame_count = 0
        fps_t0 = time.monotonic()
        try:
            while self._running:
                self.step_once()
                frame_count += 1
                now = time.monotonic()
                dt = now - fps_t0
                if dt >= 1.0:
                    self.state.fps = frame_count / dt
                    frame_count = 0
                    fps_t0 = now
        finally:
            self.stop()

    def stop(self) -> None:
        self._running = False
        if self.mjpeg is not None:
            self.mjpeg.stop()
        self.sync.stop()
        self.mavlink.stop()
        self.camera.close()
        self.queue.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="SAR-Pi5 Vision & Store-and-Forward Service")
    parser.add_argument("--config", type=str, default="config/sar_vision.json")
    parser.add_argument("--gcs-host", type=str, default=None)
    parser.add_argument("--gcs-port", type=int, default=None)
    parser.add_argument("--camera", choices=["picamera2", "opencv", "mock"], default=None)
    parser.add_argument("--detector", choices=["yolo11", "mock"], default=None)
    args = parser.parse_args(argv)

    cfg = load_config(args.config)
    if args.gcs_host:
        cfg["gcs_host"] = args.gcs_host
    if args.gcs_port:
        cfg["gcs_port"] = args.gcs_port
    if args.camera:
        cfg["camera_backend"] = args.camera
    if args.detector:
        cfg["detector_backend"] = args.detector

    svc = SarVisionService(cfg)

    def _sig_handler(_signum: int, _frame: Any) -> None:
        svc.stop()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)
    svc.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
