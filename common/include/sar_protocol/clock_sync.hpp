#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include "sar_protocol/error.hpp"

namespace sar::time {

struct ClockSyncSample {
    std::int64_t rtt_ms{0};
    std::int64_t offset_ms{0};
};

[[nodiscard]] Result<ClockSyncSample> computeClockSyncSample(
    std::int64_t t1_client_tx_ms,
    std::int64_t t2_server_rx_ms,
    std::int64_t t3_server_tx_ms,
    std::int64_t t4_client_rx_ms) noexcept;

class ClockSyncEstimator {
public:
    explicit ClockSyncEstimator(std::size_t window_size = 5) noexcept;

    [[nodiscard]] Result<ClockSyncSample> addSample(std::int64_t t1_client_tx_ms,
                                                    std::int64_t t2_server_rx_ms,
                                                    std::int64_t t3_server_tx_ms,
                                                    std::int64_t t4_client_rx_ms);

    [[nodiscard]] std::optional<std::int64_t> estimatedOffsetMs() const noexcept;
    [[nodiscard]] std::int64_t toGcsTimestampMs(std::int64_t pi_local_ms) const noexcept;
    [[nodiscard]] std::size_t sampleCount() const noexcept;
    void reset() noexcept;

private:
    std::size_t window_size_{5};
    std::deque<ClockSyncSample> samples_;
};

} // namespace sar::time
