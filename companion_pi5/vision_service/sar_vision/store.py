"""SQLite WAL Store-and-Forward queue for zero-loss detection sync over intermittent Wi-Fi."""

from __future__ import annotations

import json
import sqlite3
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(slots=True)
class QueuedDetection:
    event_uuid: str
    header_json: dict[str, Any]
    jpeg_bytes: bytes
    created_ms: int
    attempts: int


class StoreAndForwardQueue:
    """Thread-safe persistent SQLite WAL queue (synced=0/1) keyed by event_uuid."""

    def __init__(self, db_path: str | Path) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._conn = sqlite3.connect(str(self.db_path), check_same_thread=False)
        self._conn.execute("PRAGMA journal_mode=WAL;")
        self._conn.execute("PRAGMA synchronous=NORMAL;")
        self._conn.execute(
            """
            CREATE TABLE IF NOT EXISTS detection_queue (
                event_uuid   TEXT PRIMARY KEY,
                header_json  TEXT NOT NULL,
                jpeg_blob    BLOB NOT NULL,
                created_ms   INTEGER NOT NULL,
                synced       INTEGER NOT NULL DEFAULT 0,
                synced_ms    INTEGER,
                ack_status   TEXT,
                attempts     INTEGER NOT NULL DEFAULT 0
            )
            """
        )
        self._conn.execute(
            "CREATE INDEX IF NOT EXISTS idx_queue_unsynced ON detection_queue(synced, created_ms)"
        )
        self._conn.commit()

    def enqueue(self, event_uuid: str, header_obj: dict[str, Any], jpeg_bytes: bytes) -> bool:
        now_ms = int(time.time() * 1000)
        hdr_text = json.dumps(header_obj, separators=(",", ":"), ensure_ascii=False)
        with self._lock:
            cur = self._conn.execute(
                """
                INSERT OR IGNORE INTO detection_queue
                    (event_uuid, header_json, jpeg_blob, created_ms, synced, attempts)
                VALUES (?, ?, ?, ?, 0, 0)
                """,
                (event_uuid, hdr_text, sqlite3.Binary(jpeg_bytes), now_ms),
            )
            self._conn.commit()
            return cur.rowcount > 0

    def next_unsynced(self, limit: int = 10) -> list[QueuedDetection]:
        with self._lock:
            rows = self._conn.execute(
                """
                SELECT event_uuid, header_json, jpeg_blob, created_ms, attempts
                FROM detection_queue
                WHERE synced = 0
                ORDER BY created_ms ASC
                LIMIT ?
                """,
                (limit,),
            ).fetchall()
        out: list[QueuedDetection] = []
        for ev_uuid, hdr_txt, blob, created_ms, attempts in rows:
            out.append(
                QueuedDetection(
                    event_uuid=ev_uuid,
                    header_json=json.loads(hdr_txt),
                    jpeg_bytes=bytes(blob),
                    created_ms=created_ms,
                    attempts=attempts,
                )
            )
        return out

    def record_attempt(self, event_uuid: str) -> None:
        with self._lock:
            self._conn.execute(
                "UPDATE detection_queue SET attempts = attempts + 1 WHERE event_uuid = ?",
                (event_uuid,),
            )
            self._conn.commit()

    def mark_acked(self, event_uuid: str, ack_status: str = "ACCEPTED") -> bool:
        now_ms = int(time.time() * 1000)
        with self._lock:
            cur = self._conn.execute(
                """
                UPDATE detection_queue
                SET synced = 1, synced_ms = ?, ack_status = ?
                WHERE event_uuid = ?
                """,
                (now_ms, ack_status, event_uuid),
            )
            self._conn.commit()
            return cur.rowcount > 0

    def unsynced_count(self) -> int:
        with self._lock:
            row = self._conn.execute(
                "SELECT COUNT(*) FROM detection_queue WHERE synced = 0"
            ).fetchone()
            return int(row[0]) if row else 0

    def total_count(self) -> int:
        with self._lock:
            row = self._conn.execute("SELECT COUNT(*) FROM detection_queue").fetchone()
            return int(row[0]) if row else 0

    def close(self) -> None:
        with self._lock:
            self._conn.close()
