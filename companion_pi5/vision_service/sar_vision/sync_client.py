"""Reconnecting SAR1 TCP :14560 client with SQLite Store-and-Forward drain & VISION_CMD handling."""

from __future__ import annotations

import json
import os
import select
import socket
import subprocess
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable

from sar_vision.geo import CameraMount
from sar_vision.protocol import (
    FrameDecoder,
    MSG_DETECTION_ACK,
    MSG_DETECTION_EVENT,
    MSG_PI_HEALTH,
    MSG_TIME_SYNC_REQ,
    MSG_TIME_SYNC_RESP,
    MSG_VISION_CMD,
    MSG_VISION_CMD_ACK,
    SarFrame,
    encode_frame,
)
from sar_vision.store import StoreAndForwardQueue


@dataclass
class RuntimeState:
    fps: float = 0.0
    camera_ok: bool = False
    mavlink_ok: bool = False
    active_model: str = "yolo11n.pt"
    dedup_radius_m: float = 5.0
    geo_mode: str = "attitude_compensated"
    paused: bool = False
    camera_mount: CameraMount = field(default_factory=CameraMount)
    capture_now_flag: bool = False


def _read_pi_cpu_temp_c() -> float:
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except OSError:
        return 42.0


def _read_load_pct() -> float:
    try:
        load1, _, _ = os.getloadavg()
        cpus = max(1, os.cpu_count() or 4)
        return round(min(100.0, (load1 / cpus) * 100.0), 1)
    except (AttributeError, OSError):
        return 25.0


def discover_tailscale_peers(timeout_s: float = 1.5) -> list[str]:
    """Returns online IPv4 Tailscale peer addresses, or [] if Tailscale is unavailable."""
    try:
        proc = subprocess.run(
            ["tailscale", "status", "--json"],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        if proc.returncode != 0 or not proc.stdout:
            return []
        data = json.loads(proc.stdout)
        peers = data.get("Peer") or {}
        if not isinstance(peers, dict):
            return []
        out: list[str] = []
        for info in peers.values():
            if not isinstance(info, dict) or not info.get("Online"):
                continue
            for ip in info.get("TailscaleIPs") or []:
                ip_s = str(ip).strip()
                if ip_s and "." in ip_s and ":" not in ip_s and ip_s not in out:
                    out.append(ip_s)
        return out
    except (OSError, ValueError, subprocess.SubprocessError):
        return []


class SarTcpSyncClient:
    """Background TCP client draining StoreAndForwardQueue to GCS SarBridgeServer (:14560)."""

    def __init__(
        self,
        gcs_host: str,
        gcs_port: int,
        queue: StoreAndForwardQueue,
        state: RuntimeState,
        on_command: Callable[[str, dict[str, Any]], tuple[bool, str]] | None = None,
        health_interval_s: float = 1.0,
        reconnect_delay_s: float = 2.0,
        gcs_hosts: list[str] | None = None,
        auto_discover_tailscale: bool = True,
        peer_discoverer: Callable[[], list[str]] | None = None,
    ) -> None:
        candidates: list[str] = []
        for h in [gcs_host, *(gcs_hosts or [])]:
            hs = str(h).strip()
            if hs and hs not in candidates:
                candidates.append(hs)
        if not candidates:
            candidates = ["127.0.0.1"]

        self.gcs_hosts = candidates
        self.gcs_host = candidates[0]
        self.gcs_port = gcs_port
        self.queue = queue
        self.state = state
        self.on_command = on_command
        self.health_interval_s = health_interval_s
        self.reconnect_delay_s = reconnect_delay_s
        self.auto_discover_tailscale = bool(auto_discover_tailscale)
        self._peer_discoverer = peer_discoverer if peer_discoverer is not None else discover_tailscale_peers

        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._decoder = FrameDecoder()
        self._in_flight: dict[str, float] = {}  # event_uuid -> tx_mono_s
        self._connected = False
        self._host_index = 0
        self._active_host = candidates[0]
        self._time_sync_seq = 0
        self._clock_offset_ms: float | None = None

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def active_gcs_host(self) -> str:
        return self._active_host

    @property
    def clock_offset_ms(self) -> float | None:
        return self._clock_offset_ms

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sar_tcp_sync", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.5)
            self._thread = None
        self._close_socket()

    def _close_socket(self) -> None:
        self._connected = False
        self._in_flight.clear()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        self._decoder = FrameDecoder()

    def _connect(self) -> bool:
        self._close_socket()
        n = len(self.gcs_hosts)
        for offset in range(n):
            idx = (self._host_index + offset) % n
            host = self.gcs_hosts[idx]
            try:
                sock = socket.create_connection((host, self.gcs_port), timeout=1.5)
                sock.setblocking(False)
                self._sock = sock
                self._connected = True
                self._host_index = idx
                self._active_host = host
                self._send_time_sync()
                return True
            except OSError:
                continue

        if self.auto_discover_tailscale:
            for peer_ip in self._peer_discoverer():
                ip = str(peer_ip).strip()
                if not ip or ip in self.gcs_hosts:
                    continue
                try:
                    sock = socket.create_connection((ip, self.gcs_port), timeout=1.5)
                    sock.setblocking(False)
                    self._sock = sock
                    self._connected = True
                    self._active_host = ip
                    self._send_time_sync()
                    return True
                except OSError:
                    continue

        self._host_index = (self._host_index + 1) % n
        return False

    def _send_bytes(self, data: bytes) -> bool:
        if self._sock is None:
            return False
        try:
            self._sock.sendall(data)
            return True
        except OSError:
            self._close_socket()
            return False

    def _send_time_sync(self) -> None:
        self._time_sync_seq += 1
        frame = encode_frame(
            MSG_TIME_SYNC_REQ,
            {"seq": self._time_sync_seq, "t1_client_tx_ms": int(time.time() * 1000)},
        )
        self._send_bytes(frame)

    def _send_health(self) -> None:
        hdr = {
            "ts_ms": int(time.time() * 1000),
            "fps": round(self.state.fps, 2),
            "cpu_temp_c": _read_pi_cpu_temp_c(),
            "cpu_load_pct": _read_load_pct(),
            "mem_pct": 40.0,
            "unsynced_count": self.queue.unsynced_count(),
            "wifi_rssi_dbm": -58,
            "camera_ok": self.state.camera_ok,
            "mavlink_ok": self.state.mavlink_ok,
            "active_model": self.state.active_model,
            "dedup_radius_m": self.state.dedup_radius_m,
            "camera_mount": self.state.camera_mount.to_dict(),
        }
        self._send_bytes(encode_frame(MSG_PI_HEALTH, hdr))

    def _drain_queue(self) -> None:
        now = time.monotonic()
        # Expire unacked in-flight entries after 5 s so they retry cleanly
        expired = [u for u, ts in self._in_flight.items() if (now - ts) > 5.0]
        for u in expired:
            del self._in_flight[u]

        if len(self._in_flight) >= 4:
            return

        pending = self.queue.next_unsynced(limit=4)
        for item in pending:
            if item.event_uuid in self._in_flight:
                continue
            hdr = dict(item.header_json)
            hdr["ts_send_ms"] = int(time.time() * 1000)
            frame = encode_frame(MSG_DETECTION_EVENT, hdr, item.jpeg_bytes)
            if not self._send_bytes(frame):
                return
            self.queue.record_attempt(item.event_uuid)
            self._in_flight[item.event_uuid] = now

    def _handle_frame(self, frame: SarFrame) -> None:
        if frame.msg_type == MSG_DETECTION_ACK:
            ev_uuid = str(frame.header.get("event_uuid", ""))
            status = str(frame.header.get("status", "ACCEPTED"))
            if ev_uuid:
                self._in_flight.pop(ev_uuid, None)
                if status in ("ACCEPTED", "DUPLICATE_ACK"):
                    self.queue.mark_acked(ev_uuid, status)
        elif frame.msg_type == MSG_TIME_SYNC_RESP:
            t4 = int(time.time() * 1000)
            t1 = int(frame.header.get("t1_client_tx_ms", 0))
            t2 = int(frame.header.get("t2_server_rx_ms", 0))
            t3 = int(frame.header.get("t3_server_tx_ms", 0))
            if t1 > 0 and t2 > 0 and t3 > 0:
                self._clock_offset_ms = ((t2 - t1) + (t3 - t4)) / 2.0
        elif frame.msg_type == MSG_VISION_CMD:
            cmd_id = str(frame.header.get("cmd_id", ""))
            action = str(frame.header.get("action", ""))
            params = frame.header.get("params") or {}
            if not isinstance(params, dict):
                params = {}
            ok, msg = (True, "OK")
            if self.on_command is not None:
                ok, msg = self.on_command(action, params)
            ack = encode_frame(
                MSG_VISION_CMD_ACK,
                {"cmd_id": cmd_id, "accepted": ok, "message": msg},
            )
            self._send_bytes(ack)

    def _run(self) -> None:
        last_health = 0.0
        last_sync = 0.0
        while not self._stop.is_set():
            if not self._connected:
                if not self._connect():
                    self._stop.wait(self.reconnect_delay_s)
                    continue
                last_health = 0.0
                last_sync = time.monotonic()

            assert self._sock is not None
            try:
                readable, _, _ = select.select([self._sock], [], [], 0.1)
                if readable:
                    chunk = self._sock.recv(65536)
                    if not chunk:
                        self._close_socket()
                        continue
                    for frame in self._decoder.feed(chunk):
                        self._handle_frame(frame)
            except (OSError, ValueError):
                self._close_socket()
                continue

            now = time.monotonic()
            if (now - last_health) >= self.health_interval_s:
                self._send_health()
                last_health = now
            if (now - last_sync) >= 30.0:
                self._send_time_sync()
                last_sync = now

            self._drain_queue()
