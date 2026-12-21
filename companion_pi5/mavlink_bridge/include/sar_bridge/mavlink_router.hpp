#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <span>
#include <vector>

#include "sar_bridge/bridge_config.hpp"
#include "sar_bridge/link.hpp"
#include "sar_bridge/mavlink_headers.hpp"
#include "sar_bridge/telemetry_buffer.hpp"

namespace sar::bridge {

struct RouterStats {
    bool fc_connected{false};
    bool mavlink_ok{false};
    std::uint8_t vehicle_sysid{0};
    std::uint8_t vehicle_compid{0};
    std::int64_t last_vehicle_hb_age_ms{-1};
    std::uint64_t rx_packets{0};              // valid MAVLink packets received from FC
    std::uint64_t tx_packets{0};              // packets successfully sent to FC (from GCS/Vision + companion HB)
    std::uint64_t dropped_packets{0};         // FC vehicle seq gaps
    std::uint64_t rejected_vision_packets{0}; // upstream packets blocked by vision_read_only
    std::uint64_t fc_reconnect_attempts{0};
    double packet_loss_pct{0.0};
    double rx_hz{0.0};
    std::size_t pose_buffer_size{0};
    std::int64_t uptime_ms{0};
};

class MavlinkRouter final {
public:
    static constexpr std::int64_t kMinReconnectBackoffMs = 500;
    static constexpr std::int64_t kMaxReconnectBackoffMs = 5000;
    static constexpr std::int64_t kCompanionHeartbeatIntervalMs = 1000;

    explicit MavlinkRouter(BridgeConfig config,
                           std::unique_ptr<IByteLink> fc_link,
                           std::unique_ptr<IByteLink> gcs_link,
                           std::unique_ptr<IByteLink> vision_link = nullptr,
                           std::vector<std::unique_ptr<IByteLink>> extra_out_links = {});

    MavlinkRouter(const MavlinkRouter&) = delete;
    MavlinkRouter& operator=(const MavlinkRouter&) = delete;
    MavlinkRouter(MavlinkRouter&&) = delete;
    MavlinkRouter& operator=(MavlinkRouter&&) = delete;
    ~MavlinkRouter() = default;

    void step(std::int64_t now_mono_ms);

    [[nodiscard]] RouterStats stats(std::int64_t now_mono_ms) const;
    [[nodiscard]] const TelemetryBuffer& telemetryBuffer() const noexcept;
    [[nodiscard]] const BridgeConfig& config() const noexcept;

private:
    struct LinkParserContext {
        mavlink_message_t rx_msg{};
        mavlink_status_t rx_status{};
    };

    void ensureLinksOpen(std::int64_t now_mono_ms);
    void scheduleFcReconnect(std::int64_t now_mono_ms) noexcept;
    void handleFcPacket(std::int64_t now_mono_ms, const mavlink_message_t& msg);
    bool forwardToFc(std::int64_t now_mono_ms, const mavlink_message_t& msg);
    void maybeSendCompanionHeartbeat(std::int64_t now_mono_ms);
    void trackVehicleSeq(std::uint8_t seq) noexcept;
    void pruneRxWindow(std::int64_t now_mono_ms) noexcept;

    template <typename Handler>
    bool drainLinkPackets(IByteLink* link, LinkParserContext& ctx, Handler&& on_packet);

    [[nodiscard]] static bool writePacketBytes(IByteLink* link,
                                               LinkParserContext* ctx,
                                               std::span<const std::uint8_t> wire_bytes);
    static void openDownstreamIfNeeded(IByteLink* link, LinkParserContext* ctx);

    BridgeConfig config_;
    std::unique_ptr<IByteLink> fc_link_;
    std::unique_ptr<IByteLink> gcs_link_;
    std::unique_ptr<IByteLink> vision_link_;
    std::vector<std::unique_ptr<IByteLink>> extra_out_links_;

    TelemetryBuffer telemetry_buffer_;

    LinkParserContext fc_ctx_{};
    LinkParserContext gcs_ctx_{};
    LinkParserContext vision_ctx_{};
    std::vector<LinkParserContext> extra_out_ctxs_;
    mavlink_status_t tx_status_{};

    bool has_started_{false};
    std::int64_t start_mono_ms_{0};

    bool has_tried_fc_open_{false};
    std::int64_t fc_backoff_ms_{kMinReconnectBackoffMs};
    std::int64_t next_fc_reconnect_ms_{0};
    std::uint64_t fc_reconnect_attempts_{0};

    bool has_last_companion_hb_{false};
    std::int64_t last_companion_hb_ms_{0};

    bool has_vehicle_hb_{false};
    std::uint8_t vehicle_sysid_{0};
    std::uint8_t vehicle_compid_{0};
    std::int64_t last_vehicle_hb_ms_{0};

    bool has_last_vehicle_seq_{false};
    std::uint8_t last_vehicle_seq_{0};

    std::uint64_t rx_packets_{0};
    std::uint64_t tx_packets_{0};
    std::uint64_t vehicle_rx_packets_{0};
    std::uint64_t dropped_packets_{0};
    std::uint64_t rejected_vision_packets_{0};
    std::deque<std::int64_t> rx_window_ms_;
};

} // namespace sar::bridge
