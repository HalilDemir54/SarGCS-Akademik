#include "sar_bridge/telemetry_buffer.hpp"

#include <algorithm>
#include <cmath>

namespace sar::bridge {
namespace {

[[nodiscard]] double wrapDegrees360(double deg) noexcept {
    if (!std::isfinite(deg)) {
        return 0.0;
    }
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) {
        r += 360.0;
    }
    if (r >= 360.0 || r == 0.0) {
        r = 0.0;
    }
    return r;
}

[[nodiscard]] double wrapDegrees180(double deg) noexcept {
    double r = wrapDegrees360(deg);
    if (r > 180.0) {
        r -= 360.0;
    }
    return r;
}

[[nodiscard]] sar::geo::VehiclePose toVehiclePose(const TelemetrySample& sample) noexcept {
    sar::geo::VehiclePose pose{};
    pose.lat_deg = sample.lat_deg;
    pose.lon_deg = sample.lon_deg;
    pose.rel_alt_m = sample.rel_alt_m;
    pose.yaw_deg = sample.yaw_deg;
    pose.roll_deg = sample.roll_deg;
    pose.pitch_deg = sample.pitch_deg;
    return pose;
}

[[nodiscard]] PoseQueryResult makeClampedResult(const TelemetrySample& sample,
                                                std::int64_t query_ts_mono_ms,
                                                std::int64_t age_ms) noexcept {
    PoseQueryResult out{};
    out.pose = toVehiclePose(sample);
    out.query_ts_mono_ms = query_ts_mono_ms;
    out.nearest_sample_age_ms = age_ms;
    out.bracket_span_ms = 0;
    out.interpolated = false;
    return out;
}

} // namespace

TelemetryBuffer::TelemetryBuffer(std::size_t capacity, std::int64_t max_staleness_ms)
    : capacity_(std::max<std::size_t>(capacity, 1)),
      max_staleness_ms_(std::max<std::int64_t>(max_staleness_ms, 1)) {}

void TelemetryBuffer::recordGlobalPosition(std::int64_t now_mono_ms,
                                           std::uint32_t time_boot_ms,
                                           double lat_deg,
                                           double lon_deg,
                                           double rel_alt_m,
                                           double hdg_deg_opt) {
    if (now_mono_ms < 0) {
        return;
    }
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(rel_alt_m)) {
        return;
    }
    if (std::isinf(hdg_deg_opt)) {
        return;
    }
    if (lat_deg < -90.0 || lat_deg > 90.0 || lon_deg < -180.0 || lon_deg > 180.0) {
        return;
    }
    if (!samples_.empty() && now_mono_ms < samples_.back().ts_mono_ms) {
        return;
    }

    // Optional GPS heading is validated above, but GLOBAL_POSITION_INT alone
    // must never satisfy attitude readiness.
    latest_.lat_deg = lat_deg;
    latest_.lon_deg = lon_deg;
    latest_.rel_alt_m = rel_alt_m;
    latest_.has_global_pos = true;

    commitSample(now_mono_ms, time_boot_ms);
}

void TelemetryBuffer::recordAttitude(std::int64_t now_mono_ms,
                                     std::uint32_t time_boot_ms,
                                     double roll_deg,
                                     double pitch_deg,
                                     double yaw_deg) {
    if (now_mono_ms < 0) {
        return;
    }
    if (!std::isfinite(roll_deg) || !std::isfinite(pitch_deg) || !std::isfinite(yaw_deg)) {
        return;
    }
    if (!samples_.empty() && now_mono_ms < samples_.back().ts_mono_ms) {
        return;
    }

    latest_.roll_deg = roll_deg;
    latest_.pitch_deg = pitch_deg;
    latest_.yaw_deg = wrapDegrees360(yaw_deg);
    latest_.has_attitude = true;

    commitSample(now_mono_ms, time_boot_ms);
}

sar::Result<PoseQueryResult> TelemetryBuffer::queryPoseAt(std::int64_t ts_mono_ms) const {
    if (samples_.empty()) {
        return sar::Result<PoseQueryResult>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "No synchronized vehicle telemetry available");
    }
    if (ts_mono_ms < 0) {
        return sar::Result<PoseQueryResult>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "Query timestamp must be non-negative");
    }

    if (ts_mono_ms <= samples_.front().ts_mono_ms) {
        const auto age_ms = samples_.front().ts_mono_ms - ts_mono_ms;
        if (age_ms > max_staleness_ms_) {
            return sar::Result<PoseQueryResult>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Telemetry sample is stale");
        }
        return sar::Result<PoseQueryResult>::makeOk(
            makeClampedResult(samples_.front(), ts_mono_ms, age_ms));
    }

    if (ts_mono_ms >= samples_.back().ts_mono_ms) {
        const auto age_ms = ts_mono_ms - samples_.back().ts_mono_ms;
        if (age_ms > max_staleness_ms_) {
            return sar::Result<PoseQueryResult>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Telemetry sample is stale");
        }
        return sar::Result<PoseQueryResult>::makeOk(
            makeClampedResult(samples_.back(), ts_mono_ms, age_ms));
    }

    const auto it = std::lower_bound(
        samples_.begin(),
        samples_.end(),
        ts_mono_ms,
        [](const TelemetrySample& sample, std::int64_t ts) noexcept {
            return sample.ts_mono_ms < ts;
        });

    if (it->ts_mono_ms == ts_mono_ms) {
        return sar::Result<PoseQueryResult>::makeOk(
            makeClampedResult(*it, ts_mono_ms, 0));
    }

    const TelemetrySample& s0 = *(it - 1);
    const TelemetrySample& s1 = *it;

    const std::int64_t d0 = ts_mono_ms - s0.ts_mono_ms;
    const std::int64_t d1 = s1.ts_mono_ms - ts_mono_ms;
    const std::int64_t nearest_age = std::min(d0, d1);
    if (nearest_age > max_staleness_ms_) {
        return sar::Result<PoseQueryResult>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "Telemetry sample is stale");
    }

    const std::int64_t span = s1.ts_mono_ms - s0.ts_mono_ms;
    const double alpha = static_cast<double>(d0) / static_cast<double>(span);

    PoseQueryResult out{};
    out.pose.lat_deg = std::lerp(s0.lat_deg, s1.lat_deg, alpha);
    out.pose.lon_deg = std::lerp(s0.lon_deg, s1.lon_deg, alpha);
    out.pose.rel_alt_m = std::lerp(s0.rel_alt_m, s1.rel_alt_m, alpha);
    out.pose.roll_deg = std::lerp(s0.roll_deg, s1.roll_deg, alpha);
    out.pose.pitch_deg = std::lerp(s0.pitch_deg, s1.pitch_deg, alpha);

    const double yaw_delta = wrapDegrees180(s1.yaw_deg - s0.yaw_deg);
    out.pose.yaw_deg = wrapDegrees360(s0.yaw_deg + alpha * yaw_delta);

    out.query_ts_mono_ms = ts_mono_ms;
    out.nearest_sample_age_ms = nearest_age;
    out.bracket_span_ms = span;
    out.interpolated = true;

    return sar::Result<PoseQueryResult>::makeOk(out);
}

std::size_t TelemetryBuffer::size() const noexcept {
    return samples_.size();
}

std::int64_t TelemetryBuffer::maxStalenessMs() const noexcept {
    return max_staleness_ms_;
}

void TelemetryBuffer::clear() noexcept {
    samples_.clear();
    latest_ = TelemetrySample{};
}

void TelemetryBuffer::commitSample(std::int64_t now_mono_ms, std::uint32_t time_boot_ms) {
    if (!latest_.has_global_pos || !latest_.has_attitude) {
        return;
    }

    TelemetrySample sample = latest_;
    sample.ts_mono_ms = now_mono_ms;
    sample.time_boot_ms = time_boot_ms;

    if (!samples_.empty() && now_mono_ms == samples_.back().ts_mono_ms) {
        samples_.back() = sample;
        return;
    }

    samples_.push_back(sample);
    while (samples_.size() > capacity_) {
        samples_.pop_front();
    }
}

} // namespace sar::bridge
