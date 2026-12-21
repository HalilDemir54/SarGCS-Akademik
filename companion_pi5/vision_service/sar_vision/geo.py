"""2-axis camera/gimbal pixel-to-WGS84 geolocation and 5 m Haversine deduplication.

Matches common/src/geo.cpp conventions (NED body/earth frames, relative_alt AGL).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_RADIUS_M = 6_378_137.0


@dataclass(slots=True)
class CameraIntrinsics:
    width_px: int = 1280
    height_px: int = 720
    hfov_deg: float = 102.0  # Pi Camera Module 3 Wide horizontal FOV
    vfov_deg: float = 67.0   # Pi Camera Module 3 Wide vertical FOV

    @property
    def fx(self) -> float:
        return (self.width_px / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)

    @property
    def fy(self) -> float:
        return (self.height_px / 2.0) / math.tan(math.radians(self.vfov_deg) / 2.0)


@dataclass(slots=True)
class CameraMount:
    pitch_deg: float = -75.0  # -90 = straight nadir, -75 = 15 deg forward tilt
    roll_deg: float = 0.0
    yaw_deg: float = 0.0
    frame: str = "body_fixed"  # body_fixed | earth_stabilized | earth_yaw_stabilized

    def to_dict(self) -> dict[str, float | str]:
        return {
            "pitch_deg": self.pitch_deg,
            "roll_deg": self.roll_deg,
            "yaw_deg": self.yaw_deg,
            "frame": self.frame,
        }


@dataclass(slots=True)
class VehiclePose:
    lat_deg: float
    lon_deg: float
    rel_alt_m: float
    yaw_deg: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0


def _rot_x(rad: float) -> tuple[tuple[float, float, float], ...]:
    c, s = math.cos(rad), math.sin(rad)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_y(rad: float) -> tuple[tuple[float, float, float], ...]:
    c, s = math.cos(rad), math.sin(rad)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(rad: float) -> tuple[tuple[float, float, float], ...]:
    c, s = math.cos(rad), math.sin(rad)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mat_vec(m: tuple[tuple[float, float, float], ...], v: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def haversine_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    p1 = math.radians(lat1_deg)
    p2 = math.radians(lat2_deg)
    dp = math.radians(lat2_deg - lat1_deg)
    dl = math.radians(lon2_deg - lon1_deg)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def project_bbox_to_wgs84(
    bbox_norm: tuple[float, float, float, float],
    pose: VehiclePose,
    mount: CameraMount,
    intrinsics: CameraIntrinsics | None = None,
    geo_mode: str = "attitude_compensated",
) -> tuple[float, float] | None:
    """Projects the bottom-center of a normalized [x, y, w, h] person bbox onto the ground plane."""
    if pose.rel_alt_m <= 0.3:
        return None

    intr = intrinsics or CameraIntrinsics()
    x, y, w, h = bbox_norm
    u_px = (x + w * 0.5) * intr.width_px
    v_px = (y + h * 0.85) * intr.height_px  # Feet/ground contact point near bottom of person bbox

    # Optical ray in camera frame: +X forward (optical axis), +Y right, +Z down
    cx = intr.width_px / 2.0
    cy = intr.height_px / 2.0
    ray_cam = (1.0, (u_px - cx) / intr.fx, (v_px - cy) / intr.fy)

    # Apply camera mount rotation (yaw -> pitch -> roll)
    ray = _mat_vec(_rot_x(math.radians(mount.roll_deg)), ray_cam)
    ray = _mat_vec(_rot_y(math.radians(mount.pitch_deg)), ray)
    ray = _mat_vec(_rot_z(math.radians(mount.yaw_deg)), ray)

    # Apply vehicle attitude depending on mount frame & geo_mode
    use_att = (geo_mode == "attitude_compensated") and (mount.frame == "body_fixed")
    if use_att:
        ray = _mat_vec(_rot_x(math.radians(pose.roll_deg)), ray)
        ray = _mat_vec(_rot_y(math.radians(pose.pitch_deg)), ray)

    if mount.frame != "earth_yaw_stabilized":
        ray = _mat_vec(_rot_z(math.radians(pose.yaw_deg)), ray)

    # Ray in NED: ray = (north, east, down); must point downward (down > 0.05)
    north, east, down = ray
    if down <= 0.05:
        return None

    scale = pose.rel_alt_m / down
    d_north = north * scale
    d_east = east * scale

    d_lat = math.degrees(d_north / EARTH_RADIUS_M)
    cos_lat = max(1e-6, math.cos(math.radians(pose.lat_deg)))
    d_lon = math.degrees(d_east / (EARTH_RADIUS_M * cos_lat))
    return (pose.lat_deg + d_lat, pose.lon_deg + d_lon)


class SpatialDeduplicator:
    """Suppresses duplicate pins within dedup_radius_m (default 5.0 m)."""

    def __init__(self, radius_m: float = 5.0) -> None:
        self.radius_m = max(0.5, float(radius_m))
        self._pins: list[tuple[float, float]] = []

    def is_duplicate(self, lat_deg: float, lon_deg: float) -> bool:
        for plat, plon in self._pins:
            if haversine_m(lat_deg, lon_deg, plat, plon) <= self.radius_m:
                return True
        return False

    def register(self, lat_deg: float, lon_deg: float) -> bool:
        """Returns True if new pin was registered, False if suppressed as duplicate."""
        if self.is_duplicate(lat_deg, lon_deg):
            return False
        self._pins.append((lat_deg, lon_deg))
        return True

    def clear(self) -> None:
        self._pins.clear()
