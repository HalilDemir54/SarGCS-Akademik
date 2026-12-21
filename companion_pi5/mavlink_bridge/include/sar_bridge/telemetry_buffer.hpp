#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>

#include "sar_protocol/error.hpp"
#include "sar_protocol/types.hpp"

namespace sar::bridge {

struct TelemetrySample {
    std::int64_t ts_mono_ms{0};
    std::uint32_t time_boot_ms{0};
    double lat_deg{0.0};
    double lon_deg{0.0};
    double rel_alt_m{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};
    double yaw_deg{0.0}; // normalized [0, 360)
    bool has_global_pos{false};
    bool has_attitude{false};
};

struct PoseQueryResult {
    sar::geo::VehiclePose pose{};
    std::int64_t query_ts_mono_ms{0};
    std::int64_t nearest_sample_age_ms{0};
    std::int64_t bracket_span_ms{0};
    bool interpolated{false};
};

class TelemetryBuffer final {
public:
    static constexpr std::size_t kDefaultCapacity = 256;
    static constexpr std::int64_t kDefaultMaxStalenessMs = 500;

    explicit TelemetryBuffer(std::size_t capacity = kDefaultCapacity,
                             std::int64_t max_staleness_ms = kDefaultMaxStalenessMs);

    void recordGlobalPosition(std::int64_t now_mono_ms,
                              std::uint32_t time_boot_ms,
                              double lat_deg,
                              double lon_deg,
                              double rel_alt_m,
                              double hdg_deg_opt = std::numeric_limits<double>::quiet_NaN());

    void recordAttitude(std::int64_t now_mono_ms,
                        std::uint32_t time_boot_ms,
                        double roll_deg,
                        double pitch_deg,
                        double yaw_deg);

    [[nodiscard]] sar::Result<PoseQueryResult> queryPoseAt(std::int64_t ts_mono_ms) const;
    [[nodiscard]] std::size_t size() const noexcept;
    [[nodiscard]] std::int64_t maxStalenessMs() const noexcept;
    void clear() noexcept;

private:
    void commitSample(std::int64_t now_mono_ms, std::uint32_t time_boot_ms);

    std::size_t capacity_{kDefaultCapacity};
    std::int64_t max_staleness_ms_{kDefaultMaxStalenessMs};
    std::deque<TelemetrySample> samples_;
    TelemetrySample latest_{};
};

} // namespace sar::bridge
