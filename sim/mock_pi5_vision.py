#!/usr/bin/env python3
"""Standalone pure-stdlib Raspberry Pi 5 Vision SAR1 TCP simulator for SAR-GCS.

Simulates the Pi 5 vision & store-and-forward service connecting over TCP to
SarBridgeServer (default 127.0.0.1:14560) using the SAR1 binary-framed JSON+JPEG
protocol defined in spec/SPEC-sar-protocol.md.

Requires only Python 3 standard library.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass, field
import hashlib
import json
import math
import select
import signal
import socket
import struct
import sys
import time
from typing import Any, Callable
import uuid


SAR1_MAGIC = b"SAR1"
SAR1_VERSION = 1
SAR1_HEADER_SIZE = 16
SAR1_MAX_HEADER_BYTES = 65536
SAR1_MAX_PAYLOAD_BYTES = 4 * 1024 * 1024

MSG_TIME_SYNC_REQ = 0x0001
MSG_TIME_SYNC_RESP = 0x0002
MSG_DETECTION_EVENT = 0x0010
MSG_DETECTION_ACK = 0x0011
MSG_PI_HEALTH = 0x0020
MSG_VISION_CMD = 0x0030
MSG_VISION_CMD_ACK = 0x0031
MSG_ERROR_FRAME = 0x00FF

DEFAULT_HOME_LAT = 40.905125
DEFAULT_HOME_LON = 29.277744

VALID_MOUNT_FRAMES = {"body_fixed", "earth_stabilized", "earth_yaw_stabilized"}
VALID_GEO_MODES = {"level_vehicle", "attitude_compensated"}

# ITU-T T.81 Table K.3 (Luminance DC differences)
_STD_DC_LUM_BITS = bytes([0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0])
_STD_DC_LUM_VALS = bytes([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11])

# ITU-T T.81 Table K.5 (Luminance AC coefficients)
_STD_AC_LUM_BITS = bytes([0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D])
_STD_AC_LUM_VALS = bytes([
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
    0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08,
    0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16,
    0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
    0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6,
    0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4,
    0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA,
    0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
])


def _build_huffman_lut(bits: bytes, vals: bytes) -> dict[int, tuple[int, int]]:
    lut: dict[int, tuple[int, int]] = {}
    code = 0
    idx = 0
    for bit_len in range(1, 17):
        count = bits[bit_len - 1]
        for _ in range(count):
            lut[vals[idx]] = (code, bit_len)
            code += 1
            idx += 1
        code <<= 1
    return lut


class _JpegBitWriter:
    def __init__(self) -> None:
        self._out = bytearray()
        self._acc = 0
        self._bits = 0

    def write_bits(self, value: int, length: int) -> None:
        for shift in range(length - 1, -1, -1):
            self._acc = (self._acc << 1) | ((value >> shift) & 1)
            self._bits += 1
            if self._bits == 8:
                self._emit_byte(self._acc)
                self._acc = 0
                self._bits = 0

    def _emit_byte(self, byte_val: int) -> None:
        self._out.append(byte_val)
        if byte_val == 0xFF:
            self._out.append(0x00)

    def finish(self) -> bytes:
        if self._bits > 0:
            pad_len = 8 - self._bits
            self.write_bits((1 << pad_len) - 1, pad_len)
        return bytes(self._out)


def _dht_segment(tc_th: int, bits: bytes, vals: bytes) -> bytes:
    body = bytes([tc_th]) + bits + vals
    return b"\xFF\xC4" + struct.pack("!H", 2 + len(body)) + body


def _build_baseline_jpeg_128x96() -> bytes:
    """Build an authentic 128x96 grayscale baseline JFIF JPEG using pure stdlib."""
    dc_lut = _build_huffman_lut(_STD_DC_LUM_BITS, _STD_DC_LUM_VALS)
    ac_lut = _build_huffman_lut(_STD_AC_LUM_BITS, _STD_AC_LUM_VALS)
    eob_code, eob_len = ac_lut[0x00]

    width, height = 128, 96
    cols, rows = width // 8, height // 8  # 16 x 12 8x8 MCUs
    quant_step = 8  # F(0,0) = 8 * (pixel - 128) => quantized DC = pixel - 128

    writer = _JpegBitWriter()
    prev_dc = 0
    for by in range(rows):
        for bx in range(cols):
            # Target-like bright patch near bbox_norm [0.42, 0.35, 0.12, 0.22]
            in_target = (6 <= bx <= 8) and (4 <= by <= 6)
            pixel_level = 216 if in_target else (52 if (bx + by) % 2 == 0 else 44)
            dc_val = pixel_level - 128
            diff = dc_val - prev_dc
            prev_dc = dc_val

            if diff == 0:
                ssss = 0
                extra = 0
            else:
                ssss = abs(diff).bit_length()
                extra = diff if diff > 0 else (diff - 1) & ((1 << ssss) - 1)

            dc_code, dc_len = dc_lut[ssss]
            writer.write_bits(dc_code, dc_len)
            if ssss > 0:
                writer.write_bits(extra, ssss)
            writer.write_bits(eob_code, eob_len)

    scan_data = writer.finish()

    app0 = (
        b"\xFF\xE0"
        + struct.pack("!H", 16)
        + b"JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    )
    dqt = b"\xFF\xDB" + struct.pack("!H", 2 + 1 + 64) + b"\x00" + bytes([quant_step] * 64)
    sof0 = b"\xFF\xC0" + struct.pack("!HBHHBBBB", 11, 8, height, width, 1, 1, 0x11, 0)
    dht_dc = _dht_segment(0x00, _STD_DC_LUM_BITS, _STD_DC_LUM_VALS)
    dht_ac = _dht_segment(0x10, _STD_AC_LUM_BITS, _STD_AC_LUM_VALS)
    sos = b"\xFF\xDA" + struct.pack("!HBBBBBB", 8, 1, 1, 0x00, 0, 63, 0)
    return b"\xFF\xD8" + app0 + dqt + sof0 + dht_dc + dht_ac + sos + scan_data + b"\xFF\xD9"


_BASE_JPEG = _build_baseline_jpeg_128x96()


def build_unique_jpeg(event_tag: str) -> bytes:
    """Return a real decodable baseline JPEG with a unique COM marker per event."""
    if not _BASE_JPEG.startswith(b"\xFF\xD8") or not _BASE_JPEG.endswith(b"\xFF\xD9"):
        raise ValueError("Invalid internal baseline JPEG")
    tag_bytes = event_tag.encode("utf-8", errors="replace")[:65530]
    com_segment = b"\xFF\xFE" + struct.pack("!H", 2 + len(tag_bytes)) + tag_bytes
    return b"\xFF\xD8" + com_segment + _BASE_JPEG[2:]


def now_ms() -> int:
    return int(time.time() * 1000.0)


def encode_frame(msg_type: int, header_obj: dict[str, Any], payload: bytes = b"") -> bytes:
    header_bytes = json.dumps(header_obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    if not (1 <= len(header_bytes) <= SAR1_MAX_HEADER_BYTES):
        raise ValueError(f"Header length out of range: {len(header_bytes)}")
    if len(payload) > SAR1_MAX_PAYLOAD_BYTES:
        raise ValueError(f"Payload length out of range: {len(payload)}")
    prefix = struct.pack(
        "!4sHHII",
        SAR1_MAGIC,
        SAR1_VERSION,
        msg_type,
        len(header_bytes),
        len(payload),
    )
    return prefix + header_bytes + payload


@dataclass(frozen=True)
class DecodedSarFrame:
    msg_type: int
    header: dict[str, Any]
    payload: bytes


class SarFrameDecoder:
    """Incremental SAR1 TCP stream decoder."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> list[DecodedSarFrame]:
        self._buf.extend(chunk)
        frames: list[DecodedSarFrame] = []

        while len(self._buf) >= SAR1_HEADER_SIZE:
            magic, version, msg_type, header_len, payload_len = struct.unpack_from(
                "!4sHHII", self._buf, 0
            )
            if magic != SAR1_MAGIC:
                raise ValueError(f"Invalid SAR1 magic: {magic!r}")
            if version != SAR1_VERSION:
                raise ValueError(f"Unsupported SAR1 version: {version}")
            if header_len == 0 or header_len > SAR1_MAX_HEADER_BYTES:
                raise ValueError(f"Invalid SAR1 header_len: {header_len}")
            if payload_len > SAR1_MAX_PAYLOAD_BYTES:
                raise ValueError(f"Oversized SAR1 payload_len: {payload_len}")

            total_len = SAR1_HEADER_SIZE + header_len + payload_len
            if len(self._buf) < total_len:
                break

            header_raw = bytes(self._buf[SAR1_HEADER_SIZE : SAR1_HEADER_SIZE + header_len])
            payload = bytes(self._buf[SAR1_HEADER_SIZE + header_len : total_len])
            del self._buf[:total_len]

            header_obj = json.loads(header_raw.decode("utf-8"))
            if not isinstance(header_obj, dict):
                raise ValueError("SAR1 header JSON must be an object")
            frames.append(DecodedSarFrame(msg_type=msg_type, header=header_obj, payload=payload))

        return frames


@dataclass
class VisionState:
    active_model: str = "yolo11n"
    dedup_radius_m: float = 5.0
    geo_mode: str = "attitude_compensated"
    paused: bool = False
    camera_mount: dict[str, Any] = field(
        default_factory=lambda: {
            "pitch_deg": -75.0,
            "roll_deg": 0.0,
            "yaw_deg": 0.0,
            "frame": "body_fixed",
        }
    )
    track_seq: int = 1
    capture_requests: int = 0


def build_pi_health(state: VisionState) -> dict[str, Any]:
    return {
        "ts_ms": now_ms(),
        "fps": 0.0 if state.paused else 24.5,
        "cpu_temp_c": 54.0,
        "cpu_load_pct": 58.0,
        "mem_pct": 46.0,
        "unsynced_count": 0,
        "wifi_rssi_dbm": -58,
        "camera_ok": True,
        "mavlink_ok": True,
        "active_model": state.active_model,
        "dedup_radius_m": state.dedup_radius_m,
        "camera_mount": dict(state.camera_mount),
    }


def build_detection_event(
    *,
    event_uuid: str,
    track_id: int,
    vehicle_lat: float,
    vehicle_lon: float,
    yaw_deg: float,
    state: VisionState,
    jpeg_bytes: bytes,
    target_lat: float | None = None,
    target_lon: float | None = None,
    confidence: float = 0.89,
    bbox_norm: list[float] | None = None,
) -> dict[str, Any]:
    ts_cap = now_ms()
    header: dict[str, Any] = {
        "event_uuid": event_uuid,
        "track_id": track_id,
        "ts_capture_ms": ts_cap,
        "ts_send_ms": ts_cap + 18,
        "vehicle_lat": vehicle_lat,
        "vehicle_lon": vehicle_lon,
        "rel_alt_m": 32.0,
        "yaw_deg": yaw_deg,
        "roll_deg": 0.5,
        "pitch_deg": -1.5,
        "camera_mount": dict(state.camera_mount),
        "confidence": confidence,
        "bbox_norm": bbox_norm if bbox_norm is not None else [0.42, 0.35, 0.12, 0.22],
        "geo_mode": state.geo_mode,
        "model_name": state.active_model,
        "jpeg_size": len(jpeg_bytes),
        "payload_sha256": hashlib.sha256(jpeg_bytes).hexdigest(),
    }
    if target_lat is not None and target_lon is not None:
        header["target_lat"] = target_lat
        header["target_lon"] = target_lon
    else:
        header["target_lat"] = None
        header["target_lon"] = None
    return header


def apply_vision_command(
    cmd_header: dict[str, Any],
    state: VisionState,
) -> tuple[dict[str, Any], bool, bool]:
    """Apply a VISION_CMD frame to VisionState.

    Returns (ack_header, should_emit_health, should_capture_now).
    """
    cmd_id = str(cmd_header.get("cmd_id", ""))
    action = str(cmd_header.get("action", ""))
    params = cmd_header.get("params")
    if not isinstance(params, dict):
        params = {}

    if action == "SET_CAMERA_MOUNT":
        try:
            pitch = float(params.get("pitch_deg", state.camera_mount["pitch_deg"]))
            roll = float(params.get("roll_deg", state.camera_mount["roll_deg"]))
            yaw = float(params.get("yaw_deg", state.camera_mount["yaw_deg"]))
        except (TypeError, ValueError):
            return {"cmd_id": cmd_id, "accepted": False, "message": "Invalid camera_mount number"}, False, False
        frame = str(params.get("frame", state.camera_mount["frame"]))
        if (
            not (math.isfinite(pitch) and -90.0 <= pitch <= 90.0)
            or not (math.isfinite(roll) and -90.0 <= roll <= 90.0)
            or not (math.isfinite(yaw) and -180.0 <= yaw <= 360.0)
            or frame not in VALID_MOUNT_FRAMES
        ):
            return {"cmd_id": cmd_id, "accepted": False, "message": "camera_mount out of range"}, False, False
        state.camera_mount = {
            "pitch_deg": pitch,
            "roll_deg": roll,
            "yaw_deg": yaw,
            "frame": frame,
        }
        return {"cmd_id": cmd_id, "accepted": True, "message": "Camera mount updated"}, True, False

    if action == "SET_MODEL":
        model = params.get("model", params.get("model_name", params.get("active_model", "")))
        if not isinstance(model, str) or not model.strip():
            return {"cmd_id": cmd_id, "accepted": False, "message": "Missing model name"}, False, False
        state.active_model = model.strip()
        return {"cmd_id": cmd_id, "accepted": True, "message": f"Model set to {state.active_model}"}, True, False

    if action == "SET_DEDUP_RADIUS":
        raw_r = params.get("radius_m", params.get("dedup_radius_m"))
        try:
            radius = float(raw_r)  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return {"cmd_id": cmd_id, "accepted": False, "message": "Invalid radius_m"}, False, False
        if not math.isfinite(radius) or radius < 0.0:
            return {"cmd_id": cmd_id, "accepted": False, "message": "radius_m must be >= 0"}, False, False
        state.dedup_radius_m = radius
        return {"cmd_id": cmd_id, "accepted": True, "message": f"Dedup radius set to {radius:.2f} m"}, True, False

    if action == "SET_GEO_MODE":
        geo_mode = str(params.get("geo_mode", ""))
        if geo_mode not in VALID_GEO_MODES:
            return {"cmd_id": cmd_id, "accepted": False, "message": f"Invalid geo_mode: {geo_mode}"}, False, False
        state.geo_mode = geo_mode
        return {"cmd_id": cmd_id, "accepted": True, "message": f"Geo mode set to {geo_mode}"}, False, False

    if action == "PAUSE":
        state.paused = True
        return {"cmd_id": cmd_id, "accepted": True, "message": "Vision pipeline paused"}, True, False

    if action == "RESUME":
        state.paused = False
        return {"cmd_id": cmd_id, "accepted": True, "message": "Vision pipeline resumed"}, True, False

    if action == "CAPTURE_NOW":
        state.capture_requests += 1
        return {"cmd_id": cmd_id, "accepted": True, "message": "Manual capture triggered"}, False, True

    return {"cmd_id": cmd_id, "accepted": False, "message": f"Unknown action: {action}"}, False, False


class SarTcpClient:
    """Non-blocking select-driven SAR1 TCP client handling interleaved frames."""

    def __init__(self, sock: socket.socket, state: VisionState) -> None:
        self._sock = sock
        self._sock.setblocking(False)
        self._state = state
        self._decoder = SarFrameDecoder()
        self._rx_queue: deque[DecodedSarFrame] = deque()
        self._capture_pending = False
        self._closed = False
        self._last_health_tx = 0.0

    def send_frame(self, msg_type: int, header_obj: dict[str, Any], payload: bytes = b"") -> None:
        raw = encode_frame(msg_type, header_obj, payload)
        view = memoryview(raw)
        sent = 0
        while sent < len(raw):
            _, writable, _ = select.select([], [self._sock], [], 5.0)
            if not writable:
                raise TimeoutError("Timed out waiting for socket write readiness")
            n = self._sock.send(view[sent:])
            if n <= 0:
                raise ConnectionError("Socket send returned 0 bytes")
            sent += n

    def emit_health(self) -> None:
        self.send_frame(MSG_PI_HEALTH, build_pi_health(self._state))
        self._last_health_tx = time.monotonic()

    def _handle_inbound_frame(self, frame: DecodedSarFrame) -> None:
        if frame.msg_type == MSG_VISION_CMD:
            ack_obj, emit_health_now, capture_now = apply_vision_command(frame.header, self._state)
            print(
                f"[VISION_CMD] action={frame.header.get('action')} "
                f"accepted={ack_obj['accepted']} msg={ack_obj['message']}"
            )
            self.send_frame(MSG_VISION_CMD_ACK, ack_obj)
            if emit_health_now:
                self.emit_health()
            if capture_now:
                self._capture_pending = True
            return

        if frame.msg_type == MSG_ERROR_FRAME:
            print(
                f"[ERROR_FRAME] code={frame.header.get('code')} "
                f"message={frame.header.get('message')}",
                file=sys.stderr,
            )
        self._rx_queue.append(frame)

    def poll(self, timeout_s: float) -> None:
        if self._closed:
            return
        readable, _, _ = select.select([self._sock], [], [], max(0.0, timeout_s))
        if not readable:
            return
        while True:
            try:
                chunk = self._sock.recv(65536)
            except BlockingIOError:
                break
            if not chunk:
                self._closed = True
                break
            for frame in self._decoder.feed(chunk):
                self._handle_inbound_frame(frame)

    def maybe_emit_periodic_health(self, period_s: float = 1.0) -> None:
        if time.monotonic() - self._last_health_tx >= period_s:
            self.emit_health()

    def pop_capture_pending(self) -> bool:
        pending = self._capture_pending
        self._capture_pending = False
        return pending

    def wait_for_frame(
        self,
        expected_type: int,
        matcher: Callable[[DecodedSarFrame], bool],
        timeout_s: float = 5.0,
    ) -> DecodedSarFrame:
        deadline = time.monotonic() + timeout_s
        while True:
            for idx, frame in enumerate(self._rx_queue):
                if frame.msg_type == expected_type and matcher(frame):
                    del self._rx_queue[idx]
                    return frame
            if self._closed:
                raise ConnectionError("SAR1 TCP connection closed by server while waiting for frame")
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError(f"Timed out waiting for SAR1 frame 0x{expected_type:04X}")
            self.poll(min(0.05, remaining))


def run_simulation(args: argparse.Namespace, stop_flag: Callable[[], bool]) -> int:
    if not (1 <= args.port <= 65535):
        print(f"[ERROR] Invalid port: {args.port}", file=sys.stderr)
        return 2
    if args.count < 0 or args.interval < 0.0 or args.wait_cmd_sec < 0.0 or args.duration < 0.0:
        print("[ERROR] count/interval/wait-cmd-sec/duration must be >= 0", file=sys.stderr)
        return 2

    start_mono = time.monotonic()
    hard_deadline = (start_mono + args.duration) if args.duration > 0.0 else None

    state = VisionState()
    print(f"[CONNECT] Connecting to SAR1 server {args.host}:{args.port} ...")
    raw_sock = socket.create_connection((args.host, args.port), timeout=5.0)
    client = SarTcpClient(raw_sock, state)

    try:
        # 1. Clock synchronization handshake
        t1 = now_ms()
        client.send_frame(MSG_TIME_SYNC_REQ, {"seq": 1, "t1_client_tx_ms": t1})
        sync_resp = client.wait_for_frame(
            MSG_TIME_SYNC_RESP,
            lambda f: f.header.get("seq") == 1,
            timeout_s=5.0,
        )
        t4 = now_ms()
        t2 = int(sync_resp.header["t2_server_rx_ms"])
        t3 = int(sync_resp.header["t3_server_tx_ms"])
        rtt_ms = (t4 - t1) - (t3 - t2)
        offset_ms = ((t2 - t1) + (t3 - t4)) / 2.0
        print(f"[TIME_SYNC] seq=1 rtt_ms={rtt_ms} offset_ms={offset_ms:.1f}")

        # 2. Initial PI_HEALTH
        client.emit_health()
        print("[PI_HEALTH] Initial health emitted (model=yolo11n, pitch=-75.0)")

        def send_detection_and_wait_ack(
            header: dict[str, Any],
            jpeg_bytes: bytes,
            expected_status: str,
            label: str,
        ) -> None:
            ev_uuid = str(header["event_uuid"])
            client.send_frame(MSG_DETECTION_EVENT, header, jpeg_bytes)
            ack = client.wait_for_frame(
                MSG_DETECTION_ACK,
                lambda f: f.header.get("event_uuid") == ev_uuid,
                timeout_s=5.0,
            )
            status = str(ack.header.get("status", ""))
            print(
                f"[{label}] uuid={ev_uuid} status={status} "
                f"geo=({header.get('target_lat')},{header.get('target_lon')}) "
                f"sha256={str(header['payload_sha256'])[:12]}..."
            )
            if status != expected_status:
                raise RuntimeError(
                    f"Expected DETECTION_ACK status {expected_status!r} for {ev_uuid}, "
                    f"got {status!r} (error_code={ack.header.get('error_code')!r}, "
                    f"message={ack.header.get('message')!r})"
                )

        def maybe_emit_manual_capture() -> None:
            if not client.pop_capture_pending():
                return
            cap_uuid = str(uuid.uuid4())
            cap_jpeg = build_unique_jpeg(f"capture-now-{cap_uuid}")
            cap_hdr = build_detection_event(
                event_uuid=cap_uuid,
                track_id=state.track_seq,
                vehicle_lat=DEFAULT_HOME_LAT,
                vehicle_lon=DEFAULT_HOME_LON,
                yaw_deg=0.0,
                state=state,
                jpeg_bytes=cap_jpeg,
                target_lat=None,
                target_lon=None,
                confidence=0.90,
            )
            state.track_seq += 1
            send_detection_and_wait_ack(cap_hdr, cap_jpeg, "ACCEPTED", "CAPTURE_NOW")

        def poll_until(wait_until: float) -> None:
            while not stop_flag():
                if hard_deadline is not None and time.monotonic() >= hard_deadline:
                    break
                rem = wait_until - time.monotonic()
                if rem <= 0.0:
                    break
                client.poll(min(0.05, rem))
                client.maybe_emit_periodic_health(1.0)
                maybe_emit_manual_capture()

        first_event: tuple[dict[str, Any], bytes] | None = None

        # 3. Primary detections around Default Home (>= 20 m apart; odd indices omit target_lat/lon)
        for idx in range(args.count):
            if stop_flag() or (hard_deadline is not None and time.monotonic() >= hard_deadline):
                break
            ev_uuid = str(uuid.uuid4())
            jpeg_bytes = build_unique_jpeg(f"primary-{idx + 1}-{ev_uuid}")
            # Spread detections by ~28 m increments so distinct targets are created (> 5 m)
            dlat = idx * 0.00020
            dlon = idx * 0.00022
            veh_lat = round(DEFAULT_HOME_LAT + dlat, 7)
            veh_lon = round(DEFAULT_HOME_LON + dlon, 7)

            # Leave target_lat/lon null on odd indices (or when count==1) to exercise GCS projection
            omit_target = (args.count == 1) or (idx % 2 == 1)
            tgt_lat = None if omit_target else veh_lat
            tgt_lon = None if omit_target else veh_lon

            header = build_detection_event(
                event_uuid=ev_uuid,
                track_id=state.track_seq,
                vehicle_lat=veh_lat,
                vehicle_lon=veh_lon,
                yaw_deg=(45.0 * idx) % 360.0,
                state=state,
                jpeg_bytes=jpeg_bytes,
                target_lat=tgt_lat,
                target_lon=tgt_lon,
                confidence=round(0.89 - 0.02 * (idx % 4), 2),
            )
            state.track_seq += 1
            send_detection_and_wait_ack(header, jpeg_bytes, "ACCEPTED", f"DETECTION #{idx + 1}")
            if first_event is None:
                first_event = (header, jpeg_bytes)

            if args.interval > 0.0 and (idx + 1 < args.count or args.send_duplicate or args.send_cluster):
                poll_until(time.monotonic() + args.interval)

        # 4. Duplicate UUID resend -> must receive DUPLICATE_ACK
        if args.send_duplicate and first_event is not None and not stop_flag():
            if hard_deadline is None or time.monotonic() < hard_deadline:
                dup_hdr = dict(first_event[0])
                dup_hdr["ts_send_ms"] = now_ms()
                send_detection_and_wait_ack(dup_hdr, first_event[1], "DUPLICATE_ACK", "DUPLICATE")
                if args.interval > 0.0 and args.send_cluster:
                    poll_until(time.monotonic() + args.interval)

        # 5. Clustered detection (< 3 m from event #1) -> must cluster into target_id=1
        if args.send_cluster and first_event is not None and not stop_flag():
            if hard_deadline is None or time.monotonic() < hard_deadline:
                base_hdr = first_event[0]
                cluster_uuid = str(uuid.uuid4())
                cluster_jpeg = build_unique_jpeg(f"cluster-{cluster_uuid}")
                if base_hdr.get("target_lat") is not None and base_hdr.get("target_lon") is not None:
                    # ~2.17 m offset from event #1's target coordinate
                    c_tgt_lat: float | None = round(float(base_hdr["target_lat"]) + 0.000018, 7)
                    c_tgt_lon: float | None = round(float(base_hdr["target_lon"]) + 0.000010, 7)
                    c_veh_lat = round(float(base_hdr["vehicle_lat"]) + 0.000018, 7)
                    c_veh_lon = round(float(base_hdr["vehicle_lon"]) + 0.000010, 7)
                else:
                    # Event #1 was GCS-projected; shift vehicle position by ~2.0 m with identical attitude/mount
                    c_tgt_lat = None
                    c_tgt_lon = None
                    c_veh_lat = round(float(base_hdr["vehicle_lat"]) + 0.000018, 7)
                    c_veh_lon = round(float(base_hdr["vehicle_lon"]) + 0.000010, 7)

                cluster_hdr = build_detection_event(
                    event_uuid=cluster_uuid,
                    track_id=int(base_hdr["track_id"]),
                    vehicle_lat=c_veh_lat,
                    vehicle_lon=c_veh_lon,
                    yaw_deg=float(base_hdr["yaw_deg"]),
                    state=state,
                    jpeg_bytes=cluster_jpeg,
                    target_lat=c_tgt_lat,
                    target_lon=c_tgt_lon,
                    confidence=0.92,
                    bbox_norm=list(base_hdr["bbox_norm"]),
                )
                send_detection_and_wait_ack(cluster_hdr, cluster_jpeg, "ACCEPTED", "CLUSTER")

        # 6. Wait window for VISION_CMD + periodic PI_HEALTH
        wait_deadline: float | None = None
        if args.wait_cmd_sec > 0.0:
            wait_deadline = time.monotonic() + args.wait_cmd_sec
            if hard_deadline is not None:
                wait_deadline = min(wait_deadline, hard_deadline)
        elif hard_deadline is not None:
            wait_deadline = hard_deadline

        if wait_deadline is not None:
            poll_until(wait_deadline)

        # 7. Final PI_HEALTH reflecting applied VISION_CMD state changes
        client.emit_health()
        print("[DONE] Final PI_HEALTH emitted; closing connection cleanly.")
        return 0
    finally:
        try:
            raw_sock.shutdown(socket.SHUT_WR)
        except OSError:
            pass
        raw_sock.close()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Mock Raspberry Pi 5 Vision SAR1 TCP client simulator (Default Home)"
    )
    parser.add_argument("--host", default="127.0.0.1", help="SAR GCS TCP host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=14560, help="SAR GCS TCP port (default: 14560)")
    parser.add_argument(
        "--count",
        type=int,
        default=3,
        help="Number of primary distinct detections around Default Home (default: 3)",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.8,
        help="Delay in seconds between emitted scenario events (default: 0.8)",
    )
    parser.add_argument(
        "--send-duplicate",
        action="store_true",
        help="Resend event #1 with identical UUID and JPEG to verify DUPLICATE_ACK",
    )
    parser.add_argument(
        "--send-cluster",
        action="store_true",
        help="Send an additional unique-UUID detection < 3 m from event #1 to verify clustering",
    )
    parser.add_argument(
        "--wait-cmd-sec",
        type=float,
        default=0.0,
        help="Seconds to stay connected polling VISION_CMD and emitting PI_HEALTH after scenario",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Overall runtime limit in seconds (0 = exit right after scenario + --wait-cmd-sec)",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)
    if hasattr(sys.stderr, "reconfigure"):
        sys.stderr.reconfigure(line_buffering=True)
    args = parse_args(argv)
    running = True

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_signal)

    return run_simulation(args, lambda: not running)


if __name__ == "__main__":
    raise SystemExit(main())
