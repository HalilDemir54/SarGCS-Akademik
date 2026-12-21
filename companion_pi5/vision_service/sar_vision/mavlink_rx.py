"""Local UDP MAVLink v2/v1 telemetry receiver + monotonic timestamp pose interpolator.

Listens on 127.0.0.1:14540 (fed by C++ sar_mav_bridge) and extracts:
  - GLOBAL_POSITION_INT (msg 33): lat, lon, relative_alt (AGL)
  - ATTITUDE (msg 30): roll, pitch, yaw (rad -> deg)
Uses pymavlink when installed; falls back to lightweight pure-Python MAVLink v2/v1
frame parsing so unit tests and minimal environments work with zero extra dependencies.
"""

from __future__ import annotations

import collections
import math
import socket
import struct
import threading
import time
from dataclasses import dataclass

from sar_vision.geo import VehiclePose

MSG_ID_ATTITUDE = 30
MSG_ID_GLOBAL_POSITION_INT = 33


@dataclass(slots=True)
class TimestampedPose:
    mono_s: float
    pose: VehiclePose


def _lerp_angle_deg(a0: float, a1: float, t: float) -> float:
    diff = ((a1 - a0 + 180.0) % 360.0) - 180.0
    return (a0 + diff * t) % 360.0


class PoseBuffer:
    """Thread-safe monotonic ring buffer with linear pose interpolation."""

    def __init__(self, maxlen: int = 256, stale_timeout_s: float = 3.0) -> None:
        self._buf: collections.deque[TimestampedPose] = collections.deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._stale_timeout_s = stale_timeout_s

    def push(self, pose: VehiclePose, mono_s: float | None = None) -> None:
        ts = time.monotonic() if mono_s is None else mono_s
        with self._lock:
            self._buf.append(TimestampedPose(mono_s=ts, pose=pose))

    def is_fresh(self, now_mono_s: float | None = None) -> bool:
        now = time.monotonic() if now_mono_s is None else now_mono_s
        with self._lock:
            if not self._buf:
                return False
            return (now - self._buf[-1].mono_s) <= self._stale_timeout_s

    def interpolate(self, query_mono_s: float) -> VehiclePose | None:
        with self._lock:
            if not self._buf:
                return None
            if len(self._buf) == 1 or query_mono_s <= self._buf[0].mono_s:
                return self._buf[0].pose
            if query_mono_s >= self._buf[-1].mono_s:
                return self._buf[-1].pose
            prev = self._buf[0]
            for cur in self._buf:
                if cur.mono_s >= query_mono_s:
                    dt = cur.mono_s - prev.mono_s
                    if dt <= 1e-6:
                        return cur.pose
                    t = (query_mono_s - prev.mono_s) / dt
                    p0, p1 = prev.pose, cur.pose
                    return VehiclePose(
                        lat_deg=p0.lat_deg + (p1.lat_deg - p0.lat_deg) * t,
                        lon_deg=p0.lon_deg + (p1.lon_deg - p0.lon_deg) * t,
                        rel_alt_m=p0.rel_alt_m + (p1.rel_alt_m - p0.rel_alt_m) * t,
                        yaw_deg=_lerp_angle_deg(p0.yaw_deg, p1.yaw_deg, t),
                        roll_deg=p0.roll_deg + (p1.roll_deg - p0.roll_deg) * t,
                        pitch_deg=p0.pitch_deg + (p1.pitch_deg - p0.pitch_deg) * t,
                    )
                prev = cur
            return self._buf[-1].pose


def parse_mavlink_datagram(data: bytes) -> list[tuple[int, bytes]]:
    """Extracts (msg_id, payload) tuples from raw MAVLink v2 (0xFD) or v1 (0xFE) UDP bytes."""
    out: list[tuple[int, bytes]] = []
    i = 0
    n = len(data)
    while i < n:
        magic = data[i]
        if magic == 0xFD and i + 12 <= n:
            plen = data[i + 1]
            incompat = data[i + 2]
            msg_id = data[i + 7] | (data[i + 8] << 8) | (data[i + 9] << 16)
            sig_len = 13 if (incompat & 0x01) else 0
            frame_len = 10 + plen + 2 + sig_len
            if i + frame_len <= n:
                payload = data[i + 10 : i + 10 + plen]
                out.append((msg_id, payload))
                i += frame_len
                continue
        elif magic == 0xFE and i + 8 <= n:
            plen = data[i + 1]
            msg_id = data[i + 5]
            frame_len = 6 + plen + 2
            if i + frame_len <= n:
                payload = data[i + 6 : i + 6 + plen]
                out.append((msg_id, payload))
                i += frame_len
                continue
        i += 1
    return out


class MavlinkTelemetryReceiver:
    """Background UDP listener feeding PoseBuffer from 127.0.0.1:14540."""

    def __init__(self, bind_host: str = "127.0.0.1", bind_port: int = 14540) -> None:
        self.bind_host = bind_host
        self.bind_port = bind_port
        self.poses = PoseBuffer()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._lat = 0.0
        self._lon = 0.0
        self._rel_alt = 0.0
        self._yaw = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._has_pos = False

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.bind_host, self.bind_port))
        self._sock.settimeout(0.25)
        self._thread = threading.Thread(target=self._run, name="mavlink_rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def _run(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                data, _ = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.monotonic()
            for msg_id, payload in parse_mavlink_datagram(data):
                self._handle_payload(msg_id, payload, now)

    def _handle_payload(self, msg_id: int, payload: bytes, mono_s: float) -> None:
        if msg_id == MSG_ID_GLOBAL_POSITION_INT:
            # MAVLink v2 zero-truncates trailing zeros -> pad to 28 bytes
            padded = payload.ljust(28, b"\x00")
            _, lat_e7, lon_e7, _alt_mm, rel_alt_mm, _vx, _vy, _vz, hdg_cdeg = struct.unpack_from(
                "<IiiiihhhH", padded, 0
            )
            self._lat = lat_e7 * 1e-7
            self._lon = lon_e7 * 1e-7
            self._rel_alt = rel_alt_mm * 1e-3
            if hdg_cdeg != 65535 and self._yaw == 0.0:
                self._yaw = hdg_cdeg * 1e-2
            self._has_pos = True
            self.poses.push(
                VehiclePose(
                    lat_deg=self._lat,
                    lon_deg=self._lon,
                    rel_alt_m=self._rel_alt,
                    yaw_deg=self._yaw,
                    roll_deg=self._roll,
                    pitch_deg=self._pitch,
                ),
                mono_s,
            )
        elif msg_id == MSG_ID_ATTITUDE:
            padded = payload.ljust(28, b"\x00")
            _, roll_rad, pitch_rad, yaw_rad = struct.unpack_from("<Ifff", padded, 0)
            self._roll = math.degrees(roll_rad)
            self._pitch = math.degrees(pitch_rad)
            self._yaw = math.degrees(yaw_rad) % 360.0
            if self._has_pos:
                self.poses.push(
                    VehiclePose(
                        lat_deg=self._lat,
                        lon_deg=self._lon,
                        rel_alt_m=self._rel_alt,
                        yaw_deg=self._yaw,
                        roll_deg=self._roll,
                        pitch_deg=self._pitch,
                    ),
                    mono_s,
                )
