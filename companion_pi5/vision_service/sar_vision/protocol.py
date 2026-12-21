"""SAR1 binary-framed TCP protocol (16-byte big-endian header + UTF-8 JSON + JPEG).

Byte-level compatible with C++ common/src/framing.cpp and gcs_cpp SarBridgeServer.
"""

from __future__ import annotations

import hashlib
import json
import struct
from dataclasses import dataclass
from typing import Any

SAR1_MAGIC = b"SAR1"
SAR1_VERSION = 1
SAR1_HEADER_STRUCT = struct.Struct(">4sHHII")
SAR1_HEADER_SIZE = SAR1_HEADER_STRUCT.size  # 16 bytes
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


@dataclass(slots=True)
class SarFrame:
    msg_type: int
    header: dict[str, Any]
    payload: bytes = b""


def sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def encode_frame(msg_type: int, header_obj: dict[str, Any], payload: bytes = b"") -> bytes:
    header_bytes = json.dumps(header_obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    if len(header_bytes) > SAR1_MAX_HEADER_BYTES:
        raise ValueError(f"SAR1 header too large: {len(header_bytes)} bytes")
    if len(payload) > SAR1_MAX_PAYLOAD_BYTES:
        raise ValueError(f"SAR1 payload too large: {len(payload)} bytes")
    prefix = SAR1_HEADER_STRUCT.pack(
        SAR1_MAGIC,
        SAR1_VERSION,
        msg_type,
        len(header_bytes),
        len(payload),
    )
    return prefix + header_bytes + payload


class FrameDecoder:
    """Incremental streaming decoder for SAR1 frames over TCP."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[SarFrame]:
        self._buf.extend(data)
        frames: list[SarFrame] = []
        while len(self._buf) >= SAR1_HEADER_SIZE:
            magic, version, msg_type, hdr_len, pay_len = SAR1_HEADER_STRUCT.unpack_from(self._buf, 0)
            if magic != SAR1_MAGIC:
                self._buf.clear()
                raise ValueError(f"Invalid SAR1 magic: {magic!r}")
            if version != SAR1_VERSION:
                self._buf.clear()
                raise ValueError(f"Unsupported SAR1 version: {version}")
            if hdr_len > SAR1_MAX_HEADER_BYTES or pay_len > SAR1_MAX_PAYLOAD_BYTES:
                self._buf.clear()
                raise ValueError(f"SAR1 frame size out of bounds: hdr={hdr_len}, pay={pay_len}")
            total = SAR1_HEADER_SIZE + hdr_len + pay_len
            if len(self._buf) < total:
                break
            hdr_raw = bytes(self._buf[SAR1_HEADER_SIZE : SAR1_HEADER_SIZE + hdr_len])
            payload = bytes(self._buf[SAR1_HEADER_SIZE + hdr_len : total])
            del self._buf[:total]
            header_obj = json.loads(hdr_raw.decode("utf-8")) if hdr_raw else {}
            frames.append(SarFrame(msg_type=msg_type, header=header_obj, payload=payload))
        return frames
