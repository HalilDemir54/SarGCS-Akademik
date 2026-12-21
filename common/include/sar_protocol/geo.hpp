#pragma once

#include <cstdint>
#include <vector>

#include "sar_protocol/error.hpp"
#include "sar_protocol/types.hpp"

namespace sar::geo {

struct DedupDecision {
    bool is_new{true};
    std::uint32_t target_id{0};
    double distance_m{0.0};
};

struct RegisteredTarget {
    std::uint32_t id{0};
    GeoPoint location{};
    double best_confidence{0.0};
};

[[nodiscard]] double normalizeYawDeg(double yaw_deg) noexcept;

[[nodiscard]] double normalizeLonDeg(double lon_deg) noexcept;

[[nodiscard]] PixelPoint bboxGroundPixel(const NormalizedBbox& bbox,
                                          const CameraIntrinsics& camera) noexcept;

[[nodiscard]] Result<double> haversineDistanceMeters(const GeoPoint& a,
                                                     const GeoPoint& b) noexcept;

[[nodiscard]] Result<GeoPoint> offsetMetersToGeo(const GeoPoint& origin,
                                                 double north_m,
                                                 double east_m) noexcept;

[[nodiscard]] Result<GeoPoint> projectPixelToGround(
    const VehiclePose& pose,
    const CameraIntrinsics& camera,
    const CameraMount& mount,
    const PixelPoint& pixel,
    ProjectionMode mode = ProjectionMode::AttitudeCompensated,
    double max_ground_range_m = 1000.0) noexcept;

class SpatialDeduplicator {
public:
    explicit SpatialDeduplicator(double radius_m = 5.0) noexcept;

    [[nodiscard]] Result<bool> setRadiusMeters(double radius_m) noexcept;
    [[nodiscard]] double radiusMeters() const noexcept;

    [[nodiscard]] Result<DedupDecision> evaluateAndRegister(const GeoPoint& candidate,
                                                            double confidence);

    [[nodiscard]] const std::vector<RegisteredTarget>& targets() const noexcept;
    void clear() noexcept;

private:
    double radius_m_{5.0};
    std::uint32_t next_id_{1};
    std::vector<RegisteredTarget> targets_;
};

} // namespace sar::geo
