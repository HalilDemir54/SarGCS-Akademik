#include "sar_protocol/clock_sync.hpp"

#include <algorithm>
#include <numeric>
#include <vector>

namespace sar::time {

Result<ClockSyncSample> computeClockSyncSample(std::int64_t t1_client_tx_ms,
                                               std::int64_t t2_server_rx_ms,
                                               std::int64_t t3_server_tx_ms,
                                               std::int64_t t4_client_rx_ms) noexcept {
    if (t1_client_tx_ms <= 0 || t2_server_rx_ms <= 0 ||
        t3_server_tx_ms <= 0 || t4_client_rx_ms <= 0) {
        return Result<ClockSyncSample>::makeErr(ErrorCode::InvalidFieldValue,
                                                "Clock sync timestamps must be > 0");
    }
    if (t3_server_tx_ms < t2_server_rx_ms) {
        return Result<ClockSyncSample>::makeErr(ErrorCode::InvalidFieldValue,
                                                "t3_server_tx_ms must be >= t2_server_rx_ms");
    }

    const std::int64_t client_span = t4_client_rx_ms - t1_client_tx_ms;
    const std::int64_t server_proc = t3_server_tx_ms - t2_server_rx_ms;
    const std::int64_t rtt_ms = client_span - server_proc;
    if (rtt_ms < 0) {
        return Result<ClockSyncSample>::makeErr(ErrorCode::InvalidFieldValue,
                                                "Negative RTT sample rejected");
    }

    const std::int64_t d1 = t2_server_rx_ms - t1_client_tx_ms;
    const std::int64_t d2 = t3_server_tx_ms - t4_client_rx_ms;
    const std::int64_t offset_ms = std::midpoint(d1, d2);
    return Result<ClockSyncSample>::makeOk(ClockSyncSample{rtt_ms, offset_ms});
}

ClockSyncEstimator::ClockSyncEstimator(std::size_t window_size) noexcept
    : window_size_(window_size == 0 ? 1 : window_size) {}

Result<ClockSyncSample> ClockSyncEstimator::addSample(std::int64_t t1_client_tx_ms,
                                                      std::int64_t t2_server_rx_ms,
                                                      std::int64_t t3_server_tx_ms,
                                                      std::int64_t t4_client_rx_ms) {
    const auto sample = computeClockSyncSample(
        t1_client_tx_ms, t2_server_rx_ms, t3_server_tx_ms, t4_client_rx_ms);
    if (!sample.ok()) {
        return sample;
    }

    if (samples_.size() >= window_size_) {
        samples_.pop_front();
    }
    samples_.push_back(*sample.value);
    return sample;
}

std::optional<std::int64_t> ClockSyncEstimator::estimatedOffsetMs() const noexcept {
    if (samples_.empty()) {
        return std::nullopt;
    }
    std::vector<std::int64_t> offsets;
    offsets.reserve(samples_.size());
    for (const auto& s : samples_) {
        offsets.push_back(s.offset_ms);
    }
    const std::size_t mid = offsets.size() / 2;
    std::nth_element(offsets.begin(),
                     offsets.begin() + static_cast<std::ptrdiff_t>(mid),
                     offsets.end());
    return offsets[mid];
}

std::int64_t ClockSyncEstimator::toGcsTimestampMs(std::int64_t pi_local_ms) const noexcept {
    const auto off = estimatedOffsetMs();
    if (!off.has_value()) {
        return pi_local_ms;
    }
    return pi_local_ms + *off;
}

std::size_t ClockSyncEstimator::sampleCount() const noexcept {
    return samples_.size();
}

void ClockSyncEstimator::reset() noexcept {
    samples_.clear();
}

} // namespace sar::time
