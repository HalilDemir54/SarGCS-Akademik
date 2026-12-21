"""Ultralytics YOLO11 person detector + consecutive-frame temporal confirmation filter."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(slots=True)
class PersonDetection:
    track_id: int
    confidence: float
    bbox_norm: tuple[float, float, float, float]  # (x, y, w, h) normalized [0, 1]


def _bbox_iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    union = aw * ah + bw * bh - inter
    return inter / union if union > 1e-9 else 0.0


class TemporalConfirmationFilter:
    """Requires a person detection to persist across `min_consecutive` frames before emitting."""

    def __init__(self, min_consecutive: int = 3, iou_threshold: float = 0.25) -> None:
        self.min_consecutive = max(1, int(min_consecutive))
        self.iou_threshold = iou_threshold
        self._tracks: dict[int, tuple[tuple[float, float, float, float], int]] = {}
        self._next_id = 1

    def update(self, detections: list[PersonDetection]) -> list[PersonDetection]:
        confirmed: list[PersonDetection] = []
        next_tracks: dict[int, tuple[tuple[float, float, float, float], int]] = {}

        for det in detections:
            matched_id = det.track_id if det.track_id in self._tracks else 0
            if matched_id == 0:
                best_iou = self.iou_threshold
                for tid, (prev_box, _) in self._tracks.items():
                    iou = _bbox_iou(det.bbox_norm, prev_box)
                    if iou >= best_iou:
                        best_iou = iou
                        matched_id = tid
            if matched_id == 0:
                matched_id = self._next_id
                self._next_id += 1
                streak = 1
            else:
                streak = self._tracks[matched_id][1] + 1

            next_tracks[matched_id] = (det.bbox_norm, streak)
            if streak >= self.min_consecutive:
                confirmed.append(
                    PersonDetection(
                        track_id=matched_id,
                        confidence=det.confidence,
                        bbox_norm=det.bbox_norm,
                    )
                )

        self._tracks = next_tracks
        return confirmed


class Yolo11PersonDetector:
    """Direct Python Ultralytics YOLO11n/m person detector (40 FPS measured on Pi 5 64-bit)."""

    def __init__(self, model_name: str = "yolo11n.pt", conf_threshold: float = 0.45, imgsz: int = 640) -> None:
        self.model_name = model_name
        self.conf_threshold = conf_threshold
        self.imgsz = imgsz
        self._model: Any = None

    def load(self, model_name: str | None = None) -> None:
        from ultralytics import YOLO  # type: ignore

        if model_name:
            self.model_name = model_name
        self._model = YOLO(self.model_name)

    def detect(self, frame_rgb: Any, width: int, height: int) -> list[PersonDetection]:
        if self._model is None:
            self.load()
        results = self._model.predict(
            source=frame_rgb,
            classes=[0],  # COCO class 0 = person
            conf=self.conf_threshold,
            imgsz=self.imgsz,
            verbose=False,
        )
        out: list[PersonDetection] = []
        if not results:
            return out
        boxes = results[0].boxes
        if boxes is None:
            return out
        for box in boxes:
            xyxy = box.xyxy[0].tolist()
            conf = float(box.conf[0].item())
            x1 = max(0.0, min(1.0, xyxy[0] / max(1, width)))
            y1 = max(0.0, min(1.0, xyxy[1] / max(1, height)))
            x2 = max(0.0, min(1.0, xyxy[2] / max(1, width)))
            y2 = max(0.0, min(1.0, xyxy[3] / max(1, height)))
            out.append(
                PersonDetection(
                    track_id=0,
                    confidence=conf,
                    bbox_norm=(x1, y1, max(0.0, x2 - x1), max(0.0, y2 - y1)),
                )
            )
        return out


class MockPersonDetector:
    """Deterministic detector for hardware-free unit and E2E tests."""

    def __init__(self, scripted: list[list[PersonDetection]] | None = None) -> None:
        self._scripted = list(scripted or [])
        self._idx = 0
        self.model_name = "mock-yolo11n"

    def load(self, model_name: str | None = None) -> None:
        if model_name:
            self.model_name = model_name

    def detect(self, frame_rgb: Any, width: int, height: int) -> list[PersonDetection]:
        if not self._scripted:
            return [PersonDetection(track_id=1, confidence=0.88, bbox_norm=(0.45, 0.40, 0.10, 0.20))]
        res = self._scripted[self._idx % len(self._scripted)]
        self._idx += 1
        return res
