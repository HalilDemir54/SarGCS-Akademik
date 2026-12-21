#!/usr/bin/env python3
"""Standalone pure-stdlib MAVLink v2 ArduCopter simulator for SAR-GCS.

Simulates an ArduCopter quadrotor patrolling over default SAR field
(40.905125, 29.277744) over UDP (default :14550) or TCP server (default :5760).
Requires only Python 3.14 standard library.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math
import select
import signal
import socket
import struct
import time
from typing import Callable


MAVLINK_STX_V2 = 0xFD
MAVLINK_IFLAG_SIGNED = 0x01
MAVLINK_SIGNATURE_BLOCK_LEN = 13

MAV_TYPE_QUADROTOR = 2
MAV_AUTOPILOT_ARDUPILOTMEGA = 3
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_STATE_STANDBY = 3
MAV_STATE_ACTIVE = 4

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_DO_SET_HOME = 179
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511

MAV_RESULT_ACCEPTED = 0
MAV_RESULT_FAILED = 4
MAV_MISSION_ACCEPTED = 0
MAV_MISSION_INVALID_SEQUENCE = 13
MAV_MISSION_TYPE_MISSION = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6
MAV_PARAM_TYPE_INT8 = 2
MAV_PARAM_TYPE_INT16 = 4
MAV_PARAM_TYPE_INT32 = 6
MAV_PARAM_TYPE_REAL32 = 9

DEFAULT_HOME_LAT = 40.905125
DEFAULT_HOME_LON = 29.277744
GEDIK_AMSL_BASE_M = 120.0

COPTER_MODES = {
    0: "STABILIZE",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    9: "LAND",
    16: "POSHOLD",
}


@dataclass(frozen=True)
class MavMsgSpec:
    msgid: int
    crc_extra: int
    fmt: str

    @property
    def size(self) -> int:
        return struct.calcsize(self.fmt)


# Verified directly against build/_deps/mavlink_c_v2-src/ headers
MSG_SPECS: dict[int, MavMsgSpec] = {
    0: MavMsgSpec(0, 50, "<I5B"),                 # HEARTBEAT
    1: MavMsgSpec(1, 124, "<3I2Hh6Hb3I"),         # SYS_STATUS
    20: MavMsgSpec(20, 214, "<hBB16s"),           # PARAM_REQUEST_READ
    21: MavMsgSpec(21, 159, "<BB"),               # PARAM_REQUEST_LIST
    22: MavMsgSpec(22, 220, "<fHH16sB"),          # PARAM_VALUE
    23: MavMsgSpec(23, 168, "<fBB16sB"),          # PARAM_SET
    24: MavMsgSpec(24, 24, "<QiiiHHHHBBiIIIIH"),  # GPS_RAW_INT
    30: MavMsgSpec(30, 39, "<I6f"),               # ATTITUDE
    33: MavMsgSpec(33, 104, "<IiiiihhhH"),        # GLOBAL_POSITION_INT
    40: MavMsgSpec(40, 230, "<HBBB"),             # MISSION_REQUEST
    43: MavMsgSpec(43, 132, "<BBB"),              # MISSION_REQUEST_LIST
    44: MavMsgSpec(44, 221, "<HBBBI"),            # MISSION_COUNT
    45: MavMsgSpec(45, 232, "<BBB"),              # MISSION_CLEAR_ALL
    47: MavMsgSpec(47, 153, "<BBBBI"),            # MISSION_ACK
    51: MavMsgSpec(51, 196, "<HBBB"),             # MISSION_REQUEST_INT
    66: MavMsgSpec(66, 148, "<HBBBB"),            # REQUEST_DATA_STREAM
    73: MavMsgSpec(73, 38, "<4f2if2H6B"),         # MISSION_ITEM_INT
    74: MavMsgSpec(74, 20, "<4fhH"),              # VFR_HUD
    76: MavMsgSpec(76, 152, "<7fH3B"),            # COMMAND_LONG
    77: MavMsgSpec(77, 143, "<HBBiBB"),           # COMMAND_ACK
    86: MavMsgSpec(86, 5, "<Iii9fH3B"),           # SET_POSITION_TARGET_GLOBAL_INT
    253: MavMsgSpec(253, 83, "<B50sHB"),          # STATUSTEXT
}


def x25_crc_accumulate(byte_val: int, crc: int) -> int:
    tmp = byte_val ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def x25_crc_calculate(data: bytes, crc_extra: int) -> int:
    crc = 0xFFFF
    for b in data:
        crc = x25_crc_accumulate(b, crc)
    return x25_crc_accumulate(crc_extra, crc)


def trim_mavlink2_payload(payload: bytes) -> bytes:
    length = len(payload)
    while length > 1 and payload[length - 1] == 0:
        length -= 1
    return payload[:length]


class MavlinkV2Codec:
    def __init__(self, sysid: int = 1, compid: int = 1) -> None:
        self.sysid = sysid & 0xFF
        self.compid = compid & 0xFF
        self.tx_seq = 0

    def encode(self, msgid: int, *fields: object) -> bytes:
        spec = MSG_SPECS[msgid]
        raw_payload = struct.pack(spec.fmt, *fields)
        payload = trim_mavlink2_payload(raw_payload)
        header = struct.pack(
            "<BBBBBB",
            len(payload),
            0,  # incompat_flags
            0,  # compat_flags
            self.tx_seq & 0xFF,
            self.sysid,
            self.compid,
        ) + msgid.to_bytes(3, "little")
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        crc = x25_crc_calculate(header + payload, spec.crc_extra)
        return bytes([MAVLINK_STX_V2]) + header + payload + struct.pack("<H", crc)


@dataclass
class DecodedFrame:
    seq: int
    sysid: int
    compid: int
    msgid: int
    fields: tuple[object, ...]


class MavlinkV2Parser:
    """Incremental MAVLink v2 stream parser supporting partial TCP/UDP chunks."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[DecodedFrame]:
        self._buf.extend(data)
        frames: list[DecodedFrame] = []

        while self._buf:
            stx_idx = self._buf.find(MAVLINK_STX_V2)
            if stx_idx < 0:
                self._buf.clear()
                break
            if stx_idx > 0:
                del self._buf[:stx_idx]

            if len(self._buf) < 10:
                break

            payload_len = self._buf[1]
            incompat_flags = self._buf[2]
            sig_len = MAVLINK_SIGNATURE_BLOCK_LEN if (incompat_flags & MAVLINK_IFLAG_SIGNED) else 0
            total_len = 10 + payload_len + 2 + sig_len
            if len(self._buf) < total_len:
                break

            frame = bytes(self._buf[:total_len])

            seq = frame[4]
            sysid = frame[5]
            compid = frame[6]
            msgid = frame[7] | (frame[8] << 8) | (frame[9] << 16)
            raw_payload = frame[10 : 10 + payload_len]
            rx_crc = struct.unpack_from("<H", frame, 10 + payload_len)[0]

            spec = MSG_SPECS.get(msgid)
            if spec is None:
                del self._buf[:1]
                continue

            calc_crc = x25_crc_calculate(frame[1 : 10 + payload_len], spec.crc_extra)
            if calc_crc != rx_crc:
                del self._buf[:1]
                continue

            del self._buf[:total_len]
            padded = raw_payload + b"\x00" * max(0, spec.size - len(raw_payload))
            unpacked = struct.unpack(spec.fmt, padded[: spec.size])
            frames.append(DecodedFrame(seq=seq, sysid=sysid, compid=compid, msgid=msgid, fields=unpacked))

        return frames


@dataclass
class ParamRecord:
    name: str
    value: float
    param_type: int


@dataclass
class MissionRecord:
    seq: int
    command: int
    frame: int
    current: int
    autocontinue: int
    param1: float
    param2: float
    param3: float
    param4: float
    x: int
    y: int
    z: float


@dataclass
class MockArduCopter:
    codec: MavlinkV2Codec = field(default_factory=lambda: MavlinkV2Codec(1, 1))
    start_time: float = field(default_factory=time.monotonic)
    armed: bool = False
    custom_mode: int = 5  # LOITER
    home_lat: float = DEFAULT_HOME_LAT
    home_lon: float = DEFAULT_HOME_LON
    home_alt_m: float = GEDIK_AMSL_BASE_M

    lat: float = DEFAULT_HOME_LAT
    lon: float = DEFAULT_HOME_LON
    rel_alt_m: float = 35.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    groundspeed: float = 5.5
    airspeed: float = 5.8
    climb_mps: float = 0.0
    vx_cms: int = 0
    vy_cms: int = 0
    vz_cms: int = 0
    battery_pct: int = 92
    battery_mv: int = 16150
    battery_ca: int = 1240

    guided_target: tuple[float, float, float] | None = None
    patrol_angle: float = 0.0
    stream_rate_hz: int = 5

    params: list[ParamRecord] = field(default_factory=list)
    mission_items: list[MissionRecord] = field(default_factory=list)
    upload_buffer: list[MissionRecord] = field(default_factory=list)
    upload_expected_count: int = 0
    upload_next_seq: int = 0
    uploading: bool = False

    def __post_init__(self) -> None:
        if not self.params:
            self.params = [
                ParamRecord("SYSID_THISMAV", 1.0, MAV_PARAM_TYPE_INT16),
                ParamRecord("ARMING_CHECK", 1.0, MAV_PARAM_TYPE_INT32),
                ParamRecord("WPNAV_SPEED", 500.0, MAV_PARAM_TYPE_REAL32),
                ParamRecord("RTL_ALT", 3000.0, MAV_PARAM_TYPE_INT32),
                ParamRecord("FENCE_ENABLE", 1.0, MAV_PARAM_TYPE_INT8),
                ParamRecord("FENCE_TYPE", 3.0, MAV_PARAM_TYPE_INT8),
                ParamRecord("FENCE_ACTION", 1.0, MAV_PARAM_TYPE_INT8),
                ParamRecord("FENCE_ALT_MAX", 100.0, MAV_PARAM_TYPE_REAL32),
                ParamRecord("FENCE_RADIUS", 250.0, MAV_PARAM_TYPE_REAL32),
                ParamRecord("BATT_CAPACITY", 5200.0, MAV_PARAM_TYPE_INT32),
                ParamRecord("FS_THR_ENABLE", 1.0, MAV_PARAM_TYPE_INT8),
            ]
        if not self.mission_items:
            offsets = [(0.00045, 0.00055, 30.0), (0.00045, -0.00055, 35.0), (-0.00045, 0.00000, 30.0)]
            for idx, (dlat, dlon, alt) in enumerate(offsets):
                self.mission_items.append(
                    MissionRecord(
                        seq=idx,
                        command=16,
                        frame=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                        current=1 if idx == 0 else 0,
                        autocontinue=1,
                        param1=0.0,
                        param2=2.0,
                        param3=0.0,
                        param4=0.0,
                        x=round((DEFAULT_HOME_LAT + dlat) * 1e7),
                        y=round((DEFAULT_HOME_LON + dlon) * 1e7),
                        z=alt,
                    )
                )

    def boot_ms(self) -> int:
        return int((time.monotonic() - self.start_time) * 1000.0) & 0xFFFFFFFF

    def step_kinematics(self, dt: float) -> None:
        if dt <= 0.0:
            return

        meters_per_deg_lat = 111320.0
        meters_per_deg_lon = 111320.0 * math.cos(math.radians(self.home_lat))

        if self.custom_mode == 6:  # RTL
            dlat_m = (self.home_lat - self.lat) * meters_per_deg_lat
            dlon_m = (self.home_lon - self.lon) * meters_per_deg_lon
            dist = math.hypot(dlat_m, dlon_m)
            if dist > 2.0:
                speed = 6.0
                vn = speed * (dlat_m / dist)
                ve = speed * (dlon_m / dist)
                self.lat += (vn * dt) / meters_per_deg_lat
                self.lon += (ve * dt) / meters_per_deg_lon
                self.yaw_rad = math.atan2(ve, vn)
                self.groundspeed = speed
                self.vx_cms = int(vn * 100.0)
                self.vy_cms = int(ve * 100.0)
            else:
                self.groundspeed = 0.0
                self.vx_cms = 0
                self.vy_cms = 0
            self.climb_mps = 0.0
        elif self.custom_mode == 9:  # LAND
            if self.rel_alt_m > 0.0:
                self.rel_alt_m = max(0.0, self.rel_alt_m - 1.2 * dt)
                self.climb_mps = -1.2 if self.rel_alt_m > 0.0 else 0.0
            else:
                self.climb_mps = 0.0
                self.armed = False
            self.groundspeed = 0.0
            self.vx_cms = 0
            self.vy_cms = 0
        elif self.custom_mode == 4 and self.guided_target is not None:  # GUIDED
            t_lat, t_lon, t_alt = self.guided_target
            dlat_m = (t_lat - self.lat) * meters_per_deg_lat
            dlon_m = (t_lon - self.lon) * meters_per_deg_lon
            dist = math.hypot(dlat_m, dlon_m)
            if dist > 1.5:
                speed = 7.0
                vn = speed * (dlat_m / dist)
                ve = speed * (dlon_m / dist)
                self.lat += (vn * dt) / meters_per_deg_lat
                self.lon += (ve * dt) / meters_per_deg_lon
                self.yaw_rad = math.atan2(ve, vn)
                self.groundspeed = speed
                self.vx_cms = int(vn * 100.0)
                self.vy_cms = int(ve * 100.0)
            else:
                self.groundspeed = 0.2
                self.vx_cms = 0
                self.vy_cms = 0
            alt_err = t_alt - self.rel_alt_m
            self.climb_mps = max(-2.0, min(2.0, alt_err * 0.6))
            self.rel_alt_m += self.climb_mps * dt
        else:
            # Smooth circular patrol around Default Home
            radius_m = 60.0
            angular_vel = 0.11  # rad/s (~6.6 m/s)
            self.patrol_angle = (self.patrol_angle + angular_vel * dt) % (2.0 * math.pi)
            north_m = radius_m * math.cos(self.patrol_angle)
            east_m = radius_m * math.sin(self.patrol_angle)
            self.lat = self.home_lat + north_m / meters_per_deg_lat
            self.lon = self.home_lon + east_m / meters_per_deg_lon

            vn = -radius_m * angular_vel * math.sin(self.patrol_angle)
            ve = radius_m * angular_vel * math.cos(self.patrol_angle)
            self.yaw_rad = math.atan2(ve, vn)
            self.groundspeed = math.hypot(vn, ve)
            self.airspeed = self.groundspeed + 0.4
            self.vx_cms = int(vn * 100.0)
            self.vy_cms = int(ve * 100.0)
            target_alt = 35.0 + 2.0 * math.sin(self.patrol_angle * 2.0)
            prev_alt = self.rel_alt_m
            self.rel_alt_m += (target_alt - self.rel_alt_m) * min(1.0, 2.0 * dt)
            self.climb_mps = (self.rel_alt_m - prev_alt) / dt

        self.vz_cms = int(-self.climb_mps * 100.0)
        self.roll_rad = 0.14 * math.sin(self.patrol_angle * 1.5)
        self.pitch_rad = -0.06 * math.cos(self.patrol_angle)

    def encode_heartbeat(self) -> bytes:
        base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        sys_status = MAV_STATE_ACTIVE if self.armed else MAV_STATE_STANDBY
        return self.codec.encode(
            0,
            self.custom_mode,
            MAV_TYPE_QUADROTOR,
            MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            sys_status,
            3,
        )

    def encode_sys_status(self) -> bytes:
        sensors = 0x001F07FF
        return self.codec.encode(
            1,
            sensors,
            sensors,
            sensors,
            240,
            self.battery_mv,
            self.battery_ca,
            0,
            0,
            0,
            0,
            0,
            0,
            self.battery_pct,
            0,
            0,
            0,
        )

    def encode_gps_raw_int(self) -> bytes:
        yaw_cdeg = int(round((math.degrees(self.yaw_rad) % 360.0) * 100.0)) % 36000
        return self.codec.encode(
            24,
            int(time.time() * 1e6),
            round(self.lat * 1e7),
            round(self.lon * 1e7),
            round((self.home_alt_m + self.rel_alt_m) * 1000.0),
            95,   # eph (0.95 HDOP)
            135,  # epv
            int(self.groundspeed * 100.0),
            yaw_cdeg,
            3,    # 3D Fix
            14,   # satellites_visible
            round((self.home_alt_m + self.rel_alt_m + 37.0) * 1000.0),
            650,
            950,
            120,
            150000,
            0,
        )

    def encode_attitude(self) -> bytes:
        return self.codec.encode(
            30,
            self.boot_ms(),
            self.roll_rad,
            self.pitch_rad,
            self.yaw_rad,
            0.01,
            -0.01,
            0.11,
        )

    def encode_global_position_int(self) -> bytes:
        hdg_cdeg = int(round((math.degrees(self.yaw_rad) % 360.0) * 100.0)) % 36000
        return self.codec.encode(
            33,
            self.boot_ms(),
            round(self.lat * 1e7),
            round(self.lon * 1e7),
            round((self.home_alt_m + self.rel_alt_m) * 1000.0),
            round(self.rel_alt_m * 1000.0),
            self.vx_cms,
            self.vy_cms,
            self.vz_cms,
            hdg_cdeg,
        )

    def encode_vfr_hud(self) -> bytes:
        heading_deg = int(round(math.degrees(self.yaw_rad))) % 360
        return self.codec.encode(
            74,
            self.airspeed,
            self.groundspeed,
            self.home_alt_m + self.rel_alt_m,
            self.climb_mps,
            heading_deg,
            52 if self.armed else 0,
        )

    def encode_statustext(self, severity: int, text: str) -> bytes:
        raw = text.encode("utf-8", errors="replace")[:50].ljust(50, b"\x00")
        return self.codec.encode(253, severity & 0xFF, raw, 0, 0)

    def encode_param_value(self, idx: int) -> bytes:
        rec = self.params[idx]
        name_bytes = rec.name.encode("ascii", errors="ignore")[:16].ljust(16, b"\x00")
        return self.codec.encode(22, float(rec.value), len(self.params), idx, name_bytes, rec.param_type)

    def encode_command_ack(self, command: int, result: int, target_sys: int, target_comp: int) -> bytes:
        return self.codec.encode(77, command, result, 100, 0, target_sys, target_comp)

    def handle_incoming(self, frame: DecodedFrame) -> list[bytes]:
        replies: list[bytes] = []
        mid = frame.msgid

        if mid == 76:  # COMMAND_LONG
            p1, p2, _p3, _p4, p5, p6, p7, cmd, t_sys, _t_comp, _conf = frame.fields
            if t_sys in (0, 1):
                if cmd == MAV_CMD_DO_SET_MODE:
                    mode_f = float(p2)
                    if not math.isfinite(mode_f):
                        replies.append(self.encode_command_ack(cmd, MAV_RESULT_FAILED, frame.sysid, frame.compid))
                    else:
                        mode_id = round(mode_f)
                        self.custom_mode = mode_id
                        mode_name = COPTER_MODES.get(mode_id, f"MODE_{mode_id}")
                        replies.append(self.encode_command_ack(cmd, MAV_RESULT_ACCEPTED, frame.sysid, frame.compid))
                        replies.append(self.encode_statustext(6, f"Flight mode -> {mode_name}"))
                elif cmd == MAV_CMD_COMPONENT_ARM_DISARM:
                    self.armed = float(p1) > 0.5
                    replies.append(self.encode_command_ack(cmd, MAV_RESULT_ACCEPTED, frame.sysid, frame.compid))
                    replies.append(self.encode_statustext(5, "Motors ARMED" if self.armed else "Motors DISARMED"))
                elif cmd == MAV_CMD_DO_SET_HOME:
                    if float(p1) > 0.5:
                        self.home_lat = self.lat
                        self.home_lon = self.lon
                    elif abs(float(p5)) > 1e-6 or abs(float(p6)) > 1e-6:
                        self.home_lat = float(p5)
                        self.home_lon = float(p6)
                        if float(p7) != 0.0:
                            self.home_alt_m = float(p7)
                    replies.append(self.encode_command_ack(cmd, MAV_RESULT_ACCEPTED, frame.sysid, frame.compid))
                    replies.append(self.encode_statustext(6, "Home position updated"))
                elif cmd == MAV_CMD_SET_MESSAGE_INTERVAL:
                    replies.append(self.encode_command_ack(cmd, MAV_RESULT_ACCEPTED, frame.sysid, frame.compid))
                else:
                    replies.append(self.encode_command_ack(cmd, MAV_RESULT_ACCEPTED, frame.sysid, frame.compid))

        elif mid == 66:  # REQUEST_DATA_STREAM
            req_rate, t_sys, _t_comp, _stream_id, start_stop = frame.fields
            if t_sys in (0, 1) and int(start_stop) != 0 and int(req_rate) > 0:
                self.stream_rate_hz = max(1, min(20, int(req_rate)))

        elif mid == 86:  # SET_POSITION_TARGET_GLOBAL_INT
            _boot, lat_int, lon_int, alt, *_rest = frame.fields
            t_sys = frame.fields[13]
            if t_sys in (0, 1):
                self.guided_target = (lat_int / 1e7, lon_int / 1e7, float(alt))
                self.custom_mode = 4  # GUIDED
                replies.append(self.encode_statustext(6, f"GUIDED target: {lat_int/1e7:.5f},{lon_int/1e7:.5f}"))

        elif mid == 21:  # PARAM_REQUEST_LIST
            t_sys, _t_comp = frame.fields
            if t_sys in (0, 1):
                for idx in range(len(self.params)):
                    replies.append(self.encode_param_value(idx))

        elif mid == 20:  # PARAM_REQUEST_READ
            p_idx, t_sys, _t_comp, p_id_raw = frame.fields
            if t_sys in (0, 1):
                if 0 <= p_idx < len(self.params):
                    replies.append(self.encode_param_value(p_idx))
                else:
                    pname = p_id_raw.split(b"\x00", 1)[0].decode("ascii", errors="ignore")
                    for idx, rec in enumerate(self.params):
                        if rec.name == pname:
                            replies.append(self.encode_param_value(idx))
                            break

        elif mid == 23:  # PARAM_SET
            p_val, t_sys, _t_comp, p_id_raw, _p_type = frame.fields
            if t_sys in (0, 1):
                pname = p_id_raw.split(b"\x00", 1)[0].decode("ascii", errors="ignore")
                for idx, rec in enumerate(self.params):
                    if rec.name == pname:
                        rec.value = float(p_val)
                        replies.append(self.encode_param_value(idx))
                        break

        elif mid == 44:  # MISSION_COUNT (upload start)
            count, t_sys, _t_comp, m_type, _opaque = frame.fields
            if t_sys in (0, 1) and m_type == MAV_MISSION_TYPE_MISSION:
                if count == 0:
                    self.mission_items.clear()
                    self.uploading = False
                    replies.append(self.codec.encode(47, frame.sysid, frame.compid, MAV_MISSION_ACCEPTED, m_type, 0))
                else:
                    self.uploading = True
                    self.upload_buffer = []
                    self.upload_expected_count = count
                    self.upload_next_seq = 0
                    replies.append(self.codec.encode(51, 0, frame.sysid, frame.compid, m_type))

        elif mid == 73:  # MISSION_ITEM_INT (upload item)
            p1, p2, p3, p4, x, y, z, seq, cmd, t_sys, _t_comp, frm, curr, auto, m_type = frame.fields
            if t_sys in (0, 1) and m_type == MAV_MISSION_TYPE_MISSION and self.uploading:
                if seq == self.upload_next_seq:
                    self.upload_buffer.append(
                        MissionRecord(
                            seq=seq,
                            command=cmd,
                            frame=frm,
                            current=curr,
                            autocontinue=auto,
                            param1=p1,
                            param2=p2,
                            param3=p3,
                            param4=p4,
                            x=x,
                            y=y,
                            z=z,
                        )
                    )
                    self.upload_next_seq += 1
                    if self.upload_next_seq < self.upload_expected_count:
                        replies.append(
                            self.codec.encode(51, self.upload_next_seq, frame.sysid, frame.compid, m_type)
                        )
                    else:
                        self.mission_items = list(self.upload_buffer)
                        self.upload_buffer.clear()
                        self.uploading = False
                        replies.append(
                            self.codec.encode(47, frame.sysid, frame.compid, MAV_MISSION_ACCEPTED, m_type, 0)
                        )
                        replies.append(self.encode_statustext(6, f"Mission uploaded ({len(self.mission_items)} items)"))
                else:
                    replies.append(
                        self.codec.encode(47, frame.sysid, frame.compid, MAV_MISSION_INVALID_SEQUENCE, m_type, 0)
                    )

        elif mid == 43:  # MISSION_REQUEST_LIST (download start)
            t_sys, _t_comp, m_type = frame.fields
            if t_sys in (0, 1) and m_type == MAV_MISSION_TYPE_MISSION:
                replies.append(
                    self.codec.encode(44, len(self.mission_items), frame.sysid, frame.compid, m_type, 0)
                )

        elif mid in (51, 40):  # MISSION_REQUEST_INT / MISSION_REQUEST
            seq, t_sys, _t_comp, m_type = frame.fields
            if t_sys in (0, 1) and m_type == MAV_MISSION_TYPE_MISSION and seq < len(self.mission_items):
                it = self.mission_items[seq]
                replies.append(
                    self.codec.encode(
                        73,
                        it.param1,
                        it.param2,
                        it.param3,
                        it.param4,
                        it.x,
                        it.y,
                        it.z,
                        it.seq,
                        it.command,
                        frame.sysid,
                        frame.compid,
                        it.frame,
                        it.current,
                        it.autocontinue,
                        MAV_MISSION_TYPE_MISSION,
                    )
                )

        elif mid == 45:  # MISSION_CLEAR_ALL
            t_sys, _t_comp, m_type = frame.fields
            if t_sys in (0, 1) and m_type == MAV_MISSION_TYPE_MISSION:
                self.mission_items.clear()
                self.uploading = False
                replies.append(self.codec.encode(47, frame.sysid, frame.compid, MAV_MISSION_ACCEPTED, m_type, 0))
                replies.append(self.encode_statustext(6, "Mission cleared"))

        return replies


def run_udp(sim: MockArduCopter, host: str, port: int, duration: float, stop_flag: Callable[[], bool]) -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)

    target_addr = (host, port)
    parser = MavlinkV2Parser()

    def send_packets(packets: list[bytes], dest: tuple[str, int] = target_addr) -> None:
        for pkt in packets:
            try:
                sock.sendto(pkt, dest)
            except OSError:
                pass

    def poll_udp() -> None:
        while True:
            try:
                data, src = sock.recvfrom(4096)
            except (BlockingIOError, ConnectionResetError, OSError):
                break
            if not data:
                break
            for frame in parser.feed(data):
                replies = sim.handle_incoming(frame)
                if replies:
                    send_packets(replies, src)

    send_packets([sim.encode_heartbeat(), sim.encode_statustext(6, "ArduCopter Mock (Default Home) UDP hazir")])
    try:
        return _run_telemetry_loop(
            sim=sim,
            duration=duration,
            stop_flag=stop_flag,
            poll_rx=poll_udp,
            emit_tx=send_packets,
        )
    finally:
        sock.close()


def run_tcp(sim: MockArduCopter, host: str, port: int, duration: float, stop_flag: Callable[[], bool]) -> int:
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(4)
    server.setblocking(False)

    clients: dict[socket.socket, MavlinkV2Parser] = {}

    def broadcast(packets: list[bytes]) -> None:
        if not clients or not packets:
            return
        payload = b"".join(packets)
        dead: list[socket.socket] = []
        for cli in list(clients.keys()):
            try:
                cli.sendall(payload)
            except OSError:
                dead.append(cli)
        for cli in dead:
            clients.pop(cli, None)
            try:
                cli.close()
            except OSError:
                pass

    def poll_tcp() -> None:
        readable = [server, *clients.keys()]
        try:
            ready, _, _ = select.select(readable, [], [], 0.0)
        except (OSError, ValueError):
            return

        for s in ready:
            if s is server:
                try:
                    conn, _addr = server.accept()
                    conn.setblocking(False)
                    clients[conn] = MavlinkV2Parser()
                    initial = b"".join([
                        sim.encode_heartbeat(),
                        sim.encode_statustext(6, "ArduCopter Mock (Default Home) TCP hazir"),
                    ])
                    conn.sendall(initial)
                except OSError:
                    pass
            else:
                try:
                    data = s.recv(4096)
                except BlockingIOError:
                    continue
                except OSError:
                    data = b""
                if not data:
                    clients.pop(s, None)
                    try:
                        s.close()
                    except OSError:
                        pass
                    continue
                parser = clients.get(s)
                if parser is None:
                    continue
                for frame in parser.feed(data):
                    replies = sim.handle_incoming(frame)
                    if replies:
                        try:
                            s.sendall(b"".join(replies))
                        except OSError:
                            pass

    try:
        return _run_telemetry_loop(
            sim=sim,
            duration=duration,
            stop_flag=stop_flag,
            poll_rx=poll_tcp,
            emit_tx=broadcast,
        )
    finally:
        for cli in list(clients.keys()):
            try:
                cli.close()
            except OSError:
                pass
        server.close()


def _run_telemetry_loop(
    sim: MockArduCopter,
    duration: float,
    stop_flag: Callable[[], bool],
    poll_rx: Callable[[], None],
    emit_tx: Callable[[list[bytes]], None],
) -> int:
    start = time.monotonic()
    last_tick = start
    next_hb = start
    next_att = start
    next_pos = start
    next_slow = start
    next_status = start + 10.0

    while not stop_flag():
        now = time.monotonic()
        if duration > 0.0 and (now - start) >= duration:
            break

        dt = min(0.1, max(0.0, now - last_tick))
        last_tick = now
        sim.step_kinematics(dt)

        poll_rx()

        out: list[bytes] = []
        if now >= next_hb:
            out.append(sim.encode_heartbeat())
            next_hb = now + 1.0
        if now >= next_att:
            out.append(sim.encode_attitude())
            next_att = now + 0.1  # 10 Hz
        if now >= next_pos:
            out.append(sim.encode_global_position_int())
            out.append(sim.encode_vfr_hud())
            next_pos = now + 0.2  # 5 Hz
        if now >= next_slow:
            out.append(sim.encode_gps_raw_int())
            out.append(sim.encode_sys_status())
            next_slow = now + 0.5  # 2 Hz
        if now >= next_status:
            mode_name = COPTER_MODES.get(sim.custom_mode, str(sim.custom_mode))
            out.append(sim.encode_statustext(6, f"Default Home devriye | Mod={mode_name}"))
            next_status = now + 10.0

        if out:
            emit_tx(out)

        time.sleep(0.02)

    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Mock ArduCopter MAVLink v2 simulator (Default Home)")
    parser.add_argument("--transport", choices=("udp", "tcp"), default="udp", help="Transport protocol")
    parser.add_argument("--host", default="127.0.0.1", help="Target host (udp) or bind host (tcp)")
    parser.add_argument("--port", type=int, default=None, help="Port (default 14550 for udp, 5760 for tcp)")
    parser.add_argument("--duration", type=float, default=0.0, help="Run duration in seconds (0 = until signal)")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    port = args.port if args.port is not None else (14550 if args.transport == "udp" else 5760)

    running = True

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_signal)

    sim = MockArduCopter()
    if args.transport == "udp":
        return run_udp(sim, args.host, port, args.duration, lambda: not running)

    return run_tcp(sim, args.host, port, args.duration, lambda: not running)


if __name__ == "__main__":
    raise SystemExit(main())
