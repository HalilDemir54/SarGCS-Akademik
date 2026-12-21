"""Unit & E2E tests for companion_pi5/vision_service (SAR1 protocol, geo, dedup, MAVLink RX,
SQLite Store-and-Forward outage recovery, and live TCP sync client).
"""

from __future__ import annotations

import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from sar_vision.detector import MockPersonDetector, PersonDetection, TemporalConfirmationFilter
from sar_vision.geo import (
    CameraIntrinsics,
    CameraMount,
    SpatialDeduplicator,
    VehiclePose,
    haversine_m,
    project_bbox_to_wgs84,
)
from sar_vision.main import SarVisionService, load_config
from sar_vision.mjpeg_server import MjpegStreamServer
from sar_vision.mavlink_rx import (
    MSG_ID_ATTITUDE,
    MSG_ID_GLOBAL_POSITION_INT,
    PoseBuffer,
    parse_mavlink_datagram,
)
from sar_vision.protocol import (
    FrameDecoder,
    MSG_DETECTION_ACK,
    MSG_DETECTION_EVENT,
    MSG_PI_HEALTH,
    MSG_TIME_SYNC_REQ,
    MSG_TIME_SYNC_RESP,
    MSG_VISION_CMD,
    MSG_VISION_CMD_ACK,
    encode_frame,
    sha256_hex,
)
from sar_vision.store import StoreAndForwardQueue
from sar_vision.sync_client import RuntimeState, SarTcpSyncClient


class TestSarProtocolAndGeo(unittest.TestCase):
    def test_frame_roundtrip_and_fragmented_stream(self) -> None:
        payload = b"\xff\xd8\xff\xe0test-jpeg-bytes\xff\xd9"
        hdr = {"event_uuid": "u-1", "jpeg_size": len(payload), "payload_sha256": sha256_hex(payload)}
        raw = encode_frame(MSG_DETECTION_EVENT, hdr, payload)

        dec = FrameDecoder()
        frames = []
        # Feed 3 bytes at a time to test TCP fragmentation resilience
        for i in range(0, len(raw), 3):
            frames.extend(dec.feed(raw[i : i + 3]))
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].msg_type, MSG_DETECTION_EVENT)
        self.assertEqual(frames[0].header["event_uuid"], "u-1")
        self.assertEqual(frames[0].payload, payload)

    def test_nadir_center_matches_vehicle_gps(self) -> None:
        pose = VehiclePose(lat_deg=40.905125, lon_deg=29.277744, rel_alt_m=30.0, yaw_deg=0.0)
        mount = CameraMount(pitch_deg=-90.0, roll_deg=0.0, yaw_deg=0.0, frame="body_fixed")
        # Bottom-center of bbox at (0.5, 0.5) -> x=0.45, w=0.10; y + 0.85*h = 0.50
        pt = project_bbox_to_wgs84((0.45, 0.33, 0.10, 0.20), pose, mount, CameraIntrinsics())
        self.assertIsNotNone(pt)
        assert pt is not None
        self.assertLess(haversine_m(pose.lat_deg, pose.lon_deg, pt[0], pt[1]), 0.15)

    def test_angled_nose_mount_projects_forward_along_heading(self) -> None:
        pose = VehiclePose(lat_deg=40.905125, lon_deg=29.277744, rel_alt_m=20.0, yaw_deg=0.0)
        mount = CameraMount(pitch_deg=-75.0, roll_deg=0.0, yaw_deg=0.0, frame="body_fixed")
        # 15 deg forward tilt at 20 m AGL -> ~5.36 m North
        pt = project_bbox_to_wgs84((0.45, 0.33, 0.10, 0.20), pose, mount, CameraIntrinsics())
        self.assertIsNotNone(pt)
        assert pt is not None
        dist = haversine_m(pose.lat_deg, pose.lon_deg, pt[0], pt[1])
        self.assertGreater(pt[0], pose.lat_deg)
        self.assertAlmostEqual(dist, 5.36, delta=0.5)

    def test_spatial_dedup_5m_radius(self) -> None:
        dedup = SpatialDeduplicator(radius_m=5.0)
        self.assertTrue(dedup.register(40.905125, 29.277744))
        # ~2.2 m north -> suppressed
        self.assertFalse(dedup.register(40.905145, 29.277744))
        # ~11.1 m north -> accepted as new pin
        self.assertTrue(dedup.register(40.905225, 29.277744))

    def test_temporal_filter_requires_consecutive_frames(self) -> None:
        tf = TemporalConfirmationFilter(min_consecutive=3)
        box = (0.40, 0.40, 0.12, 0.22)
        self.assertEqual(tf.update([PersonDetection(0, 0.80, box)]), [])
        self.assertEqual(tf.update([PersonDetection(0, 0.82, box)]), [])
        out = tf.update([PersonDetection(0, 0.85, box)])
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0].track_id, 1)


class TestMavlinkRxAndPoseBuffer(unittest.TestCase):
    def test_pose_buffer_interpolates_and_wraps_yaw(self) -> None:
        buf = PoseBuffer()
        buf.push(VehiclePose(40.0, 29.0, 10.0, yaw_deg=350.0), mono_s=100.0)
        buf.push(VehiclePose(40.0, 29.0, 20.0, yaw_deg=10.0), mono_s=102.0)
        mid = buf.interpolate(101.0)
        self.assertIsNotNone(mid)
        assert mid is not None
        self.assertAlmostEqual(mid.rel_alt_m, 15.0, places=3)
        self.assertAlmostEqual(mid.yaw_deg % 360.0, 0.0, delta=0.5)

    def test_parse_mavlink_v2_attitude_and_gpi(self) -> None:
        # Build minimal MAVLink v2 frames (magic=0xFD) for ATTITUDE (30) and GPI (33)
        att_payload = struct.pack("<Ifff", 1000, 0.1, -0.05, 1.57)
        att_frame = bytes([0xFD, len(att_payload), 0, 0, 1, 1, 1, 30, 0, 0]) + att_payload + b"\x00\x00"
        gpi_payload = struct.pack("<IiiiihhhH", 1000, 409051250, 292777440, 50000, 25000, 0, 0, 0, 9000)
        gpi_frame = bytes([0xFD, len(gpi_payload), 0, 0, 2, 1, 1, 33, 0, 0]) + gpi_payload + b"\x00\x00"

        parsed = parse_mavlink_datagram(att_frame + gpi_frame)
        self.assertEqual([m[0] for m in parsed], [MSG_ID_ATTITUDE, MSG_ID_GLOBAL_POSITION_INT])


class TestStoreAndForwardE2E(unittest.TestCase):
    def test_sqlite_queue_buffers_offline_then_drains_on_reconnect(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            db_path = Path(tmp) / "queue.sqlite"
            q = StoreAndForwardQueue(db_path)

            # Enqueue 3 detections while GCS is OFFLINE (simulating Wi-Fi dropout)
            for idx in range(3):
                jpeg = f"\xff\xd8img-{idx}\xff\xd9".encode("latin1")
                ev_uuid = f"offline-uuid-{idx}"
                q.enqueue(
                    ev_uuid,
                    {
                        "event_uuid": ev_uuid,
                        "track_id": idx + 1,
                        "ts_capture_ms": 1700000000000 + idx * 1000,
                        "ts_send_ms": 1700000000000 + idx * 1000,
                        "vehicle_lat": 40.905125,
                        "vehicle_lon": 29.277744,
                        "rel_alt_m": 25.0,
                        "yaw_deg": 0.0,
                        "confidence": 0.91,
                        "bbox_norm": [0.4, 0.4, 0.1, 0.2],
                        "jpeg_size": len(jpeg),
                        "payload_sha256": sha256_hex(jpeg),
                    },
                    jpeg,
                )
            self.assertEqual(q.unsynced_count(), 3)

            # Now start a mock GCS TCP server and verify all 3 queued detections drain + ACK!
            received_uuids: list[str] = []
            cmd_ack_received = threading.Event()
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.bind(("127.0.0.1", 0))
            port = srv.getsockname()[1]
            srv.listen(1)
            srv.settimeout(5.0)
            stop_srv = threading.Event()

            def _server_loop() -> None:
                conn, _ = srv.accept()
                conn.settimeout(0.2)
                dec = FrameDecoder()
                sent_cmd = False
                try:
                    while not stop_srv.is_set():
                        try:
                            chunk = conn.recv(65536)
                        except socket.timeout:
                            continue
                        if not chunk:
                            break
                        for fr in dec.feed(chunk):
                            if fr.msg_type == MSG_TIME_SYNC_REQ:
                                now_ms = int(time.time() * 1000)
                                conn.sendall(
                                    encode_frame(
                                        MSG_TIME_SYNC_RESP,
                                        {
                                            "seq": fr.header["seq"],
                                            "t1_client_tx_ms": fr.header["t1_client_tx_ms"],
                                            "t2_server_rx_ms": now_ms,
                                            "t3_server_tx_ms": now_ms,
                                        },
                                    )
                                )
                            elif fr.msg_type == MSG_DETECTION_EVENT:
                                ev_uuid = fr.header["event_uuid"]
                                received_uuids.append(ev_uuid)
                                conn.sendall(
                                    encode_frame(
                                        MSG_DETECTION_ACK,
                                        {
                                            "event_uuid": ev_uuid,
                                            "status": "ACCEPTED",
                                            "gcs_rx_ms": int(time.time() * 1000),
                                        },
                                    )
                                )
                            elif fr.msg_type == MSG_PI_HEALTH and not sent_cmd:
                                sent_cmd = True
                                conn.sendall(
                                    encode_frame(
                                        MSG_VISION_CMD,
                                        {
                                            "cmd_id": "cmd-1",
                                            "action": "SET_DEDUP_RADIUS",
                                            "params": {"radius_m": 7.5},
                                        },
                                    )
                                )
                            elif fr.msg_type == MSG_VISION_CMD_ACK:
                                if fr.header.get("cmd_id") == "cmd-1" and fr.header.get("accepted"):
                                    cmd_ack_received.set()
                finally:
                    conn.close()
                    srv.close()

            t = threading.Thread(target=_server_loop, daemon=True)
            t.start()

            state = RuntimeState(camera_ok=True, mavlink_ok=True, fps=32.5)
            applied_cmds: list[tuple[str, dict]] = []

            def _on_cmd(action: str, params: dict) -> tuple[bool, str]:
                applied_cmds.append((action, params))
                return True, "applied"

            client = SarTcpSyncClient(
                "127.0.0.1", port, q, state, on_command=_on_cmd, health_interval_s=0.2, reconnect_delay_s=0.2
            )
            client.start()
            try:
                deadline = time.time() + 4.0
                while time.time() < deadline and (q.unsynced_count() > 0 or not cmd_ack_received.is_set()):
                    time.sleep(0.05)
                self.assertEqual(q.unsynced_count(), 0)
                self.assertEqual(len(received_uuids), 3)
                self.assertTrue(cmd_ack_received.is_set())
                self.assertEqual(applied_cmds[0][0], "SET_DEDUP_RADIUS")
            finally:
                client.stop()
                stop_srv.set()
                t.join(timeout=2.0)
                q.close()

    def test_service_step_once_enqueues_confirmed_person_with_dedup(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            cfg = load_config(None)
            cfg["db_path"] = str(Path(tmp) / "svc.sqlite")
            cfg["camera_backend"] = "mock"
            cfg["detector_backend"] = "mock"
            cfg["min_consecutive_frames"] = 2

            svc = SarVisionService(cfg)
            try:
                svc.camera.open()
                # Frame 1: streak=1 (not confirmed yet)
                self.assertEqual(svc.step_once(), 0)
                # Frame 2: streak=2 -> confirmed & enqueued!
                self.assertEqual(svc.step_once(), 1)
                # Frame 3: same target within 5 m -> deduplicated!
                self.assertEqual(svc.step_once(), 0)
                self.assertEqual(svc.queue.unsynced_count(), 1)
            finally:
                svc.stop()

    def test_mjpeg_server_serves_snapshot_and_stream(self) -> None:
        import urllib.request

        srv = MjpegStreamServer(bind_host="127.0.0.1", bind_port=0, max_fps=15.0)
        srv.start()
        try:
            sample = b"\xff\xd8\xff\xe0MOCKJPEG\xff\xd9"
            srv.update_frame(sample)

            with urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/snapshot.jpg", timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("Content-Type"), "image/jpeg")
                self.assertEqual(resp.read(), sample)

            with urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/stream.mjpg", timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("multipart/x-mixed-replace", resp.headers.get("Content-Type", ""))
                chunk = b""
                while sample not in chunk:
                    line = resp.readline()
                    if not line:
                        break
                    chunk += line
                self.assertIn(b"--frame", chunk)
                self.assertIn(sample, chunk)
        finally:
            srv.stop()

    def test_sync_client_failover_to_secondary_gcs_host(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            q = StoreAndForwardQueue(Path(tmp) / "fo.sqlite")
            state = RuntimeState(camera_ok=True, mavlink_ok=True, fps=20.0)

            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.bind(("127.0.0.1", 0))
            port = srv.getsockname()[1]
            srv.listen(1)
            srv.settimeout(3.0)
            connected_ev = threading.Event()

            def _accept_once() -> None:
                try:
                    conn, _ = srv.accept()
                    connected_ev.set()
                    conn.close()
                finally:
                    srv.close()

            t = threading.Thread(target=_accept_once, daemon=True)
            t.start()

            # Primary uses TEST-NET unreachable IP; secondary is live loopback
            client = SarTcpSyncClient(
                "192.0.2.1",
                port,
                q,
                state,
                gcs_hosts=["127.0.0.1"],
                health_interval_s=0.5,
                reconnect_delay_s=0.2,
            )
            client.start()
            try:
                self.assertTrue(connected_ev.wait(timeout=4.0))
                self.assertEqual(client.active_gcs_host, "127.0.0.1")
            finally:
                client.stop()
                t.join(timeout=2.0)
                q.close()

    def test_sync_client_auto_discovers_tailscale_peer_when_static_hosts_unreachable(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            q = StoreAndForwardQueue(Path(tmp) / "ts_auto.sqlite")
            state = RuntimeState(camera_ok=True, mavlink_ok=True, fps=20.0)

            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.bind(("127.0.0.1", 0))
            port = srv.getsockname()[1]
            srv.listen(1)
            srv.settimeout(4.0)
            connected_ev = threading.Event()

            def _accept_once() -> None:
                try:
                    conn, _ = srv.accept()
                    connected_ev.set()
                    conn.close()
                finally:
                    srv.close()

            t = threading.Thread(target=_accept_once, daemon=True)
            t.start()

            client = SarTcpSyncClient(
                "192.0.2.1",
                port,
                q,
                state,
                auto_discover_tailscale=True,
                peer_discoverer=lambda: ["127.0.0.1"],
                health_interval_s=0.5,
                reconnect_delay_s=0.2,
            )
            client.start()
            try:
                self.assertTrue(connected_ev.wait(timeout=4.0))
                self.assertEqual(client.active_gcs_host, "127.0.0.1")
            finally:
                client.stop()
                t.join(timeout=2.0)
                q.close()

    def test_mjpeg_status_config_and_adaptive_backoff(self) -> None:
        import json
        import urllib.request

        srv = MjpegStreamServer(
            bind_host="127.0.0.1",
            bind_port=0,
            max_fps=25.0,
            min_fps=6.0,
            jpeg_quality=80,
            min_quality=45,
            adaptive=True,
            status_provider=lambda: {"active_gcs_host": "100.64.0.10"},
        )
        srv.start()
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/status", timeout=2.0) as resp:
                self.assertEqual(resp.status, 200)
                st = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(st["target_fps"], 25.0)
                self.assertEqual(st["target_quality"], 80)
                self.assertEqual(st["active_gcs_host"], "100.64.0.10")

            with urllib.request.urlopen(
                f"http://127.0.0.1:{srv.port}/config?fps=20&quality=65&adaptive=1",
                timeout=2.0,
            ) as resp:
                self.assertEqual(resp.status, 200)
                cfg_st = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(cfg_st["target_fps"], 20.0)
                self.assertEqual(cfg_st["target_quality"], 65)
                self.assertTrue(cfg_st["adaptive"])

            # Simulate congestion -> step down fps & quality
            srv.record_send_time(180.0)
            down = srv.get_status()
            self.assertLess(down["effective_fps"], 20.0)
            self.assertLess(down["effective_quality"], 65)

            # Simulate clean link -> smooth recovery upward (EWMA decays below 25 ms with hysteresis)
            for _ in range(10):
                srv.record_send_time(5.0)
            up = srv.get_status()
            self.assertGreater(up["effective_fps"], down["effective_fps"])
            self.assertGreater(up["effective_quality"], down["effective_quality"])
        finally:
            srv.stop()

    def test_service_set_stream_config_command(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            cfg = load_config(None)
            cfg["db_path"] = str(Path(tmp) / "stream_cmd.sqlite")
            cfg["camera_backend"] = "mock"
            cfg["detector_backend"] = "mock"
            cfg["mjpeg_enabled"] = True

            svc = SarVisionService(cfg)
            try:
                ok, msg = svc._handle_vision_cmd(
                    "SET_STREAM_CONFIG",
                    {"fps": 28, "quality": 70, "adaptive": False},
                )
                self.assertTrue(ok)
                self.assertIn("28.0", msg)
                assert svc.mjpeg is not None
                st = svc.mjpeg.get_status()
                self.assertEqual(st["target_fps"], 28.0)
                self.assertEqual(st["target_quality"], 70)
                self.assertFalse(st["adaptive"])
            finally:
                svc.stop()


if __name__ == "__main__":
    unittest.main()
