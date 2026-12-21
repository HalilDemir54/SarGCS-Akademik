#include "sar_protocol/geo.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace sar::geo {
namespace {

constexpr double kEarthRadiusMeters = 6371000.0;
constexpr double kDegToRad = std::numbers::pi / 180.0;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;
constexpr double kMinDownComponent = 0.05;
constexpr double kPolarLatLimitDeg = 89.9;

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

using Mat3 = std::array<std::array<double, 3>, 3>;

[[nodiscard]] Mat3 rotX(double rad) noexcept {
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    return {{
        {{1.0, 0.0, 0.0}},
        {{0.0, c, -s}},
        {{0.0, s, c}},
    }};
}

[[nodiscard]] Mat3 rotY(double rad) noexcept {
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    return {{
        {{c, 0.0, s}},
        {{0.0, 1.0, 0.0}},
        {{-s, 0.0, c}},
    }};
}

[[nodiscard]] Mat3 rotZ(double rad) noexcept {
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    return {{
        {{c, -s, 0.0}},
        {{s, c, 0.0}},
        {{0.0, 0.0, 1.0}},
    }};
}

[[nodiscard]] Mat3 mul(const Mat3& a, const Mat3& b) noexcept {
    Mat3 out{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    return out;
}

[[nodiscard]] Vec3 mul(const Mat3& m, const Vec3& v) noexcept {
    return Vec3{
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    };
}

[[nodiscard]] bool isValidGeoCoord(const GeoPoint& pt) noexcept {
    return std::isfinite(pt.lat_deg) && std::isfinite(pt.lon_deg) &&
           pt.lat_deg >= -90.0 && pt.lat_deg <= 90.0 &&
           pt.lon_deg >= -180.0 && pt.lon_deg <= 180.0;
}

[[nodiscard]] bool isValidMountFrame(MountFrame frame) noexcept {
    return frame == MountFrame::BodyFixed ||
           frame == MountFrame::EarthStabilized ||
           frame == MountFrame::EarthYawStabilized;
}

} // namespace

double normalizeYawDeg(double yaw_deg) noexcept {
    if (!std::isfinite(yaw_deg)) {
        return 0.0;
    }
    double wrapped = std::fmod(yaw_deg, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    if (wrapped >= 360.0 || wrapped == -0.0) {
        wrapped = 0.0;
    }
    return wrapped;
}

double normalizeLonDeg(double lon_deg) noexcept {
    if (!std::isfinite(lon_deg)) {
        return 0.0;
    }
    if (lon_deg >= -180.0 && lon_deg <= 180.0) {
        return lon_deg == 0.0 ? 0.0 : lon_deg;
    }
    double shifted = std::fmod(lon_deg + 180.0, 360.0);
    if (shifted < 0.0) {
        shifted += 360.0;
    }
    double res = shifted - 180.0;
    return res == 0.0 ? 0.0 : res;
}

PixelPoint bboxGroundPixel(const NormalizedBbox& bbox,
                           const CameraIntrinsics& camera) noexcept {
    return PixelPoint{
        (bbox.x + 0.5 * bbox.w) * static_cast<double>(camera.width_px),
        (bbox.y + bbox.h) * static_cast<double>(camera.height_px),
    };
}

Result<double> haversineDistanceMeters(const GeoPoint& a, const GeoPoint& b) noexcept {
    if (!isValidGeoCoord(a) || !isValidGeoCoord(b)) {
        return Result<double>::makeErr(ErrorCode::InvalidCoordinate,
                                       "Coordinate out of range or non-finite");
    }

    const double lat1 = a.lat_deg * kDegToRad;
    const double lat2 = b.lat_deg * kDegToRad;
    const double dlat = (b.lat_deg - a.lat_deg) * kDegToRad;
    const double dlon = (b.lon_deg - a.lon_deg) * kDegToRad;

    const double sin_dlat = std::sin(dlat * 0.5);
    const double sin_dlon = std::sin(dlon * 0.5);
    const double h = sin_dlat * sin_dlat +
                     std::cos(lat1) * std::cos(lat2) * sin_dlon * sin_dlon;
    const double clamped_h = std::fmin(1.0, std::fmax(0.0, h));
    const double c = 2.0 * std::atan2(std::sqrt(clamped_h), std::sqrt(1.0 - clamped_h));
    return Result<double>::makeOk(kEarthRadiusMeters * c);
}

Result<GeoPoint> offsetMetersToGeo(const GeoPoint& origin,
                                   double north_m,
                                   double east_m) noexcept {
    if (!isValidGeoCoord(origin) || std::abs(origin.lat_deg) >= kPolarLatLimitDeg) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidCoordinate,
                                         "Origin coordinate invalid or too close to poles");
    }
    if (!std::isfinite(north_m) || !std::isfinite(east_m)) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidFieldValue,
                                         "North/East offset must be finite");
    }

    const double dlat_deg = (north_m / kEarthRadiusMeters) * kRadToDeg;
    const double cos_lat = std::cos(origin.lat_deg * kDegToRad);
    const double dlon_deg = (east_m / (kEarthRadiusMeters * cos_lat)) * kRadToDeg;

    const double lat_out = origin.lat_deg + dlat_deg;
    if (std::abs(lat_out) >= 90.0) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidCoordinate,
                                         "Projected latitude exceeds valid WGS84 bounds");
    }

    return Result<GeoPoint>::makeOk(GeoPoint{
        lat_out,
        normalizeLonDeg(origin.lon_deg + dlon_deg),
    });
}

Result<GeoPoint> projectPixelToGround(const VehiclePose& pose,
                                      const CameraIntrinsics& camera,
                                      const CameraMount& mount,
                                      const PixelPoint& pixel,
                                      ProjectionMode mode,
                                      double max_ground_range_m) noexcept {
    const GeoPoint origin{pose.lat_deg, pose.lon_deg};
    if (!isValidGeoCoord(origin) || std::abs(origin.lat_deg) >= kPolarLatLimitDeg) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidCoordinate,
                                         "Vehicle GPS coordinate invalid or too close to poles");
    }
    if (!std::isfinite(pose.rel_alt_m) || pose.rel_alt_m <= 0.0) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidAltitude,
                                         "Relative altitude must be finite and > 0");
    }
    if (!std::isfinite(pose.yaw_deg) || pose.yaw_deg < -180.0 || pose.yaw_deg > 360.0 ||
        !std::isfinite(pose.roll_deg) || pose.roll_deg < -90.0 || pose.roll_deg > 90.0 ||
        !std::isfinite(pose.pitch_deg) || pose.pitch_deg < -90.0 || pose.pitch_deg > 90.0) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidFieldValue,
                                         "Vehicle attitude angle out of valid range");
    }
    if (camera.width_px <= 0 || camera.height_px <= 0 ||
        !std::isfinite(camera.hfov_deg) || camera.hfov_deg <= 0.0 || camera.hfov_deg >= 179.0 ||
        !std::isfinite(camera.vfov_deg) || camera.vfov_deg <= 0.0 || camera.vfov_deg >= 179.0 ||
        !std::isfinite(camera.fx) || camera.fx < 0.0 ||
        !std::isfinite(camera.fy) || camera.fy < 0.0 ||
        !std::isfinite(camera.cx) || !std::isfinite(camera.cy)) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidCameraIntrinsics,
                                         "Invalid camera intrinsics");
    }
    if (!isValidMountFrame(mount.frame) ||
        !std::isfinite(mount.pitch_deg) || mount.pitch_deg < -90.0 || mount.pitch_deg > 90.0 ||
        !std::isfinite(mount.roll_deg) || mount.roll_deg < -90.0 || mount.roll_deg > 90.0 ||
        !std::isfinite(mount.yaw_deg) || mount.yaw_deg < -180.0 || mount.yaw_deg > 360.0) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidCameraMount,
                                         "Invalid camera mount angles or frame");
    }
    if (!std::isfinite(pixel.u_px) || !std::isfinite(pixel.v_px)) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidFieldValue,
                                         "Pixel coordinates must be finite");
    }
    if (!std::isfinite(max_ground_range_m) || max_ground_range_m <= 0.0) {
        return Result<GeoPoint>::makeErr(ErrorCode::InvalidFieldValue,
                                         "max_ground_range_m must be finite and > 0");
    }

    const double w = static_cast<double>(camera.width_px);
    const double h = static_cast<double>(camera.height_px);
    const double fx = (camera.fx > 0.0)
        ? camera.fx
        : (w / (2.0 * std::tan(0.5 * camera.hfov_deg * kDegToRad)));
    const double fy = (camera.fy > 0.0)
        ? camera.fy
        : (h / (2.0 * std::tan(0.5 * camera.vfov_deg * kDegToRad)));
    const double cx = (camera.cx > 0.0) ? camera.cx : (0.5 * w);
    const double cy = (camera.cy > 0.0) ? camera.cy : (0.5 * h);

    const Vec3 r_cam{
        1.0,
        (pixel.u_px - cx) / fx,
        (pixel.v_px - cy) / fy,
    };

    const Mat3 r_mount = mul(
        rotZ(normalizeYawDeg(mount.yaw_deg) * kDegToRad),
        mul(rotX(mount.roll_deg * kDegToRad), rotY(mount.pitch_deg * kDegToRad)));

    Vec3 d_ned{};
    switch (mount.frame) {
        case MountFrame::BodyFixed: {
            const double veh_roll =
                (mode == ProjectionMode::AttitudeCompensated) ? pose.roll_deg : 0.0;
            const double veh_pitch =
                (mode == ProjectionMode::AttitudeCompensated) ? pose.pitch_deg : 0.0;
            const Mat3 r_veh = mul(
                rotZ(normalizeYawDeg(pose.yaw_deg) * kDegToRad),
                mul(rotY(veh_pitch * kDegToRad), rotX(veh_roll * kDegToRad)));
            d_ned = mul(r_veh, mul(r_mount, r_cam));
            break;
        }
        case MountFrame::EarthStabilized: {
            const double combined_yaw = normalizeYawDeg(pose.yaw_deg + mount.yaw_deg);
            const Mat3 r_gimbal = mul(
                rotZ(combined_yaw * kDegToRad),
                mul(rotX(mount.roll_deg * kDegToRad), rotY(mount.pitch_deg * kDegToRad)));
            d_ned = mul(r_gimbal, r_cam);
            break;
        }
        case MountFrame::EarthYawStabilized: {
            d_ned = mul(r_mount, r_cam);
            break;
        }
    }

    const double norm = std::sqrt(d_ned.x * d_ned.x + d_ned.y * d_ned.y + d_ned.z * d_ned.z);
    if (norm <= 0.0 || !std::isfinite(norm)) {
        return Result<GeoPoint>::makeErr(ErrorCode::RayAboveHorizon,
                                         "Degenerate projection ray");
    }

    const Vec3 d_hat{d_ned.x / norm, d_ned.y / norm, d_ned.z / norm};
    if (d_hat.z <= kMinDownComponent) {
        return Result<GeoPoint>::makeErr(ErrorCode::RayAboveHorizon,
                                         "Projection ray points at or above horizon");
    }

    const double scale = pose.rel_alt_m / d_hat.z;
    const double north_m = scale * d_hat.x;
    const double east_m = scale * d_hat.y;
    const double ground_range_m = std::hypot(north_m, east_m);
    if (ground_range_m > max_ground_range_m) {
        return Result<GeoPoint>::makeErr(ErrorCode::GroundRangeExceeded,
                                         "Projected ground range exceeds maximum limit");
    }

    return offsetMetersToGeo(origin, north_m, east_m);
}

SpatialDeduplicator::SpatialDeduplicator(double radius_m) noexcept
    : radius_m_((std::isfinite(radius_m) && radius_m >= 0.0) ? radius_m : 5.0) {}

Result<bool> SpatialDeduplicator::setRadiusMeters(double radius_m) noexcept {
    if (!std::isfinite(radius_m) || radius_m < 0.0) {
        return Result<bool>::makeErr(ErrorCode::InvalidFieldValue,
                                     "Dedup radius must be finite and >= 0");
    }
    radius_m_ = radius_m;
    return Result<bool>::makeOk(true);
}

double SpatialDeduplicator::radiusMeters() const noexcept {
    return radius_m_;
}

Result<DedupDecision> SpatialDeduplicator::evaluateAndRegister(const GeoPoint& candidate,
                                                                 double confidence) {
    if (!isValidGeoCoord(candidate)) {
        return Result<DedupDecision>::makeErr(ErrorCode::InvalidCoordinate,
                                              "Candidate coordinate out of range or non-finite");
    }
    if (!std::isfinite(confidence) || confidence < 0.0 || confidence > 1.0) {
        return Result<DedupDecision>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Confidence must be finite and within [0, 1]");
    }

    std::size_t best_idx = targets_.size();
    double min_dist = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < targets_.size(); ++i) {
        const auto d = haversineDistanceMeters(targets_[i].location, candidate);
        if (!d.ok()) {
            return Result<DedupDecision>::makeErr(d.error.code, d.error.message);
        }
        if (*d.value <= radius_m_ && *d.value < min_dist) {
            min_dist = *d.value;
            best_idx = i;
        }
    }

    if (best_idx < targets_.size()) {
        auto& match = targets_[best_idx];
        if (confidence > match.best_confidence) {
            match.location = candidate;
            match.best_confidence = confidence;
        }
        return Result<DedupDecision>::makeOk(DedupDecision{
            .is_new = false,
            .target_id = match.id,
            .distance_m = min_dist,
        });
    }

    const std::uint32_t new_id = next_id_++;
    targets_.push_back(RegisteredTarget{
        .id = new_id,
        .location = candidate,
        .best_confidence = confidence,
    });
    return Result<DedupDecision>::makeOk(DedupDecision{
        .is_new = true,
        .target_id = new_id,
        .distance_m = 0.0,
    });
}

const std::vector<RegisteredTarget>& SpatialDeduplicator::targets() const noexcept {
    return targets_;
}

void SpatialDeduplicator::clear() noexcept {
    targets_.clear();
    next_id_ = 1;
}

} // namespace sar::geo
