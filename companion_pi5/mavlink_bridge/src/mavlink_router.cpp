#include "sar_bridge/mavlink_router.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <numbers>
#include <string>
#include <utility>

namespace sar::bridge {
namespace {

constexpr std::size_t kReadChunkBytes = 4096;
constexpr std::size_t kMaxReadBytesPerStep = 16U * kReadChunkBytes;
constexpr std::size_t kMaxReadIterationsPerStep = 1024;

[[nodiscard]] bool isValidVehicleHeartbeat(const mavlink_heartbeat_t& hb) noexcept {
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) {
        return false;
    }
    switch (hb.type) {
        case MAV_TYPE_GENERIC:
        case MAV_TYPE_ANTENNA_TRACKER:
        case MAV_TYPE_GCS:
        case MAV_TYPE_ONBOARD_CONTROLLER:
        case MAV_TYPE_GIMBAL:
        case MAV_TYPE_ADSB:
        case MAV_TYPE_CAMERA:
        case MAV_TYPE_CHARGING_STATION:
        case MAV_TYPE_FLARM:
        case MAV_TYPE_SERVO:
        case MAV_TYPE_ODID:
        case MAV_TYPE_BATTERY:
        case MAV_TYPE_PARACHUTE:
        case MAV_TYPE_LOG:
        case MAV_TYPE_OSD:
        case MAV_TYPE_IMU:
        case MAV_TYPE_GPS:
        case MAV_TYPE_WINCH:
        case MAV_TYPE_ILLUMINATOR:
        case MAV_TYPE_GRIPPER:
        case MAV_TYPE_RADIO:
            return false;
        default:
            return true;
    }
}

} // namespace

MavlinkRouter::MavlinkRouter(BridgeConfig config,
                             std::unique_ptr<IByteLink> fc_link,
                             std::unique_ptr<IByteLink> gcs_link,
                             std::unique_ptr<IByteLink> vision_link,
                             std::vector<std::unique_ptr<IByteLink>> extra_out_links)
    : config_(std::move(config)),
      fc_link_(std::move(fc_link)),
      gcs_link_(std::move(gcs_link)),
      vision_link_(std::move(vision_link)),
      extra_out_links_(std::move(extra_out_links)),
      extra_out_ctxs_(extra_out_links_.size()),
      telemetry_buffer_(TelemetryBuffer::kDefaultCapacity, config_.telemetry_max_staleness_ms) {}

void MavlinkRouter::step(std::int64_t now_mono_ms) {
    if (!has_started_) {
        start_mono_ms_ = now_mono_ms;
        has_started_ = true;
    }

    pruneRxWindow(now_mono_ms);
    ensureLinksOpen(now_mono_ms);

    if (!drainLinkPackets(fc_link_.get(), fc_ctx_, [this, now_mono_ms](const mavlink_message_t& msg) {
            handleFcPacket(now_mono_ms, msg);
        })) {
        scheduleFcReconnect(now_mono_ms);
    }

    (void)drainLinkPackets(gcs_link_.get(), gcs_ctx_, [this, now_mono_ms](const mavlink_message_t& msg) {
        (void)forwardToFc(now_mono_ms, msg);
    });

    (void)drainLinkPackets(vision_link_.get(), vision_ctx_, [this, now_mono_ms](const mavlink_message_t& msg) {
        if (config_.vision_read_only) {
            ++rejected_vision_packets_;
            return;
        }
        (void)forwardToFc(now_mono_ms, msg);
    });

    for (std::size_t i = 0; i < extra_out_links_.size(); ++i) {
        (void)drainLinkPackets(extra_out_links_[i].get(), extra_out_ctxs_[i], [this, now_mono_ms](const mavlink_message_t& msg) {
            (void)forwardToFc(now_mono_ms, msg);
        });
    }

    maybeSendCompanionHeartbeat(now_mono_ms);
}

RouterStats MavlinkRouter::stats(std::int64_t now_mono_ms) const {
    RouterStats out{};
    out.fc_connected = (fc_link_ != nullptr && fc_link_->isOpen());
    out.vehicle_sysid = vehicle_sysid_;
    out.vehicle_compid = vehicle_compid_;
    out.last_vehicle_hb_age_ms =
        has_vehicle_hb_ ? std::max<std::int64_t>(0, now_mono_ms - last_vehicle_hb_ms_) : -1;
    out.mavlink_ok = out.fc_connected && has_vehicle_hb_ &&
                     (out.last_vehicle_hb_age_ms <=
                      static_cast<std::int64_t>(config_.vehicle_watchdog_ms));
    out.rx_packets = rx_packets_;
    out.tx_packets = tx_packets_;
    out.dropped_packets = dropped_packets_;
    out.rejected_vision_packets = rejected_vision_packets_;
    out.fc_reconnect_attempts = fc_reconnect_attempts_;

    const std::uint64_t total_expected = vehicle_rx_packets_ + dropped_packets_;
    out.packet_loss_pct = total_expected > 0U
        ? (100.0 * static_cast<double>(dropped_packets_) / static_cast<double>(total_expected))
        : 0.0;

    const std::int64_t window_start = now_mono_ms - 1000;
    const auto window_count = std::count_if(
        rx_window_ms_.cbegin(),
        rx_window_ms_.cend(),
        [window_start, now_mono_ms](std::int64_t ts) noexcept {
            return ts >= window_start && ts <= now_mono_ms;
        });
    out.rx_hz = static_cast<double>(window_count);
    out.pose_buffer_size = telemetry_buffer_.size();
    out.uptime_ms = has_started_ ? std::max<std::int64_t>(0, now_mono_ms - start_mono_ms_) : 0;
    return out;
}

const TelemetryBuffer& MavlinkRouter::telemetryBuffer() const noexcept {
    return telemetry_buffer_;
}

const BridgeConfig& MavlinkRouter::config() const noexcept {
    return config_;
}

void MavlinkRouter::ensureLinksOpen(std::int64_t now_mono_ms) {
    if (fc_link_) {
        if (fc_link_->isOpen()) {
            has_tried_fc_open_ = true;
        } else if (!has_tried_fc_open_ || now_mono_ms >= next_fc_reconnect_ms_) {
            if (has_tried_fc_open_) {
                ++fc_reconnect_attempts_;
            }
            has_tried_fc_open_ = true;
            if (fc_link_->open() && fc_link_->isOpen()) {
                fc_backoff_ms_ = kMinReconnectBackoffMs;
                next_fc_reconnect_ms_ = now_mono_ms;
                fc_ctx_ = LinkParserContext{};
            } else {
                scheduleFcReconnect(now_mono_ms);
            }
        }
    }

    openDownstreamIfNeeded(gcs_link_.get(), &gcs_ctx_);
    openDownstreamIfNeeded(vision_link_.get(), &vision_ctx_);
    for (std::size_t i = 0; i < extra_out_links_.size(); ++i) {
        openDownstreamIfNeeded(extra_out_links_[i].get(), &extra_out_ctxs_[i]);
    }
}

void MavlinkRouter::scheduleFcReconnect(std::int64_t now_mono_ms) noexcept {
    next_fc_reconnect_ms_ = now_mono_ms + fc_backoff_ms_;
    fc_backoff_ms_ = std::min(fc_backoff_ms_ * 2, kMaxReconnectBackoffMs);
}

void MavlinkRouter::handleFcPacket(std::int64_t now_mono_ms, const mavlink_message_t& msg) {
    ++rx_packets_;
    rx_window_ms_.push_back(now_mono_ms);
    pruneRxWindow(now_mono_ms);

    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire_buf{};
    const std::uint16_t wire_len = mavlink_msg_to_send_buffer(wire_buf.data(), &msg);
    if (wire_len > 0U) {
        const std::span<const std::uint8_t> wire_span(wire_buf.data(), wire_len);
        (void)writePacketBytes(gcs_link_.get(), &gcs_ctx_, wire_span);
        (void)writePacketBytes(vision_link_.get(), &vision_ctx_, wire_span);
        for (std::size_t i = 0; i < extra_out_links_.size(); ++i) {
            (void)writePacketBytes(extra_out_links_[i].get(), &extra_out_ctxs_[i], wire_span);
        }
    }

    if (msg.sysid == 0U || msg.sysid > 255U || msg.sysid == config_.companion_sysid) {
        return;
    }

    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&msg, &hb);
        if (!isValidVehicleHeartbeat(hb)) {
            return;
        }
        if (has_vehicle_hb_ &&
            (msg.sysid != vehicle_sysid_ || msg.compid != vehicle_compid_)) {
            return;
        }
        vehicle_sysid_ = static_cast<std::uint8_t>(msg.sysid);
        vehicle_compid_ = msg.compid;
        last_vehicle_hb_ms_ = now_mono_ms;
        has_vehicle_hb_ = true;
        trackVehicleSeq(msg.seq);
        return;
    }

    if (!has_vehicle_hb_ || msg.sysid != vehicle_sysid_ || msg.compid != vehicle_compid_) {
        return;
    }

    trackVehicleSeq(msg.seq);

    if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
        mavlink_global_position_int_t gpos{};
        mavlink_msg_global_position_int_decode(&msg, &gpos);
        const double lat_deg = static_cast<double>(gpos.lat) / 1e7;
        const double lon_deg = static_cast<double>(gpos.lon) / 1e7;
        const double rel_alt_m = static_cast<double>(gpos.relative_alt) / 1000.0;
        const double hdg_opt = (gpos.hdg == (std::numeric_limits<std::uint16_t>::max)())
            ? std::numeric_limits<double>::quiet_NaN()
            : (static_cast<double>(gpos.hdg) / 100.0);
        telemetry_buffer_.recordGlobalPosition(
            now_mono_ms, gpos.time_boot_ms, lat_deg, lon_deg, rel_alt_m, hdg_opt);
    } else if (msg.msgid == MAVLINK_MSG_ID_ATTITUDE) {
        mavlink_attitude_t att{};
        mavlink_msg_attitude_decode(&msg, &att);
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        telemetry_buffer_.recordAttitude(
            now_mono_ms,
            att.time_boot_ms,
            static_cast<double>(att.roll) * kRadToDeg,
            static_cast<double>(att.pitch) * kRadToDeg,
            static_cast<double>(att.yaw) * kRadToDeg);
    }
}

bool MavlinkRouter::forwardToFc(std::int64_t now_mono_ms, const mavlink_message_t& msg) {
    if (!fc_link_ || !fc_link_->isOpen()) {
        return false;
    }
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire_buf{};
    const std::uint16_t wire_len = mavlink_msg_to_send_buffer(wire_buf.data(), &msg);
    if (wire_len == 0U) {
        return false;
    }
    if (!writePacketBytes(fc_link_.get(), &fc_ctx_, std::span<const std::uint8_t>(wire_buf.data(), wire_len))) {
        scheduleFcReconnect(now_mono_ms);
        return false;
    }
    ++tx_packets_;
    return true;
}

void MavlinkRouter::maybeSendCompanionHeartbeat(std::int64_t now_mono_ms) {
    if (!config_.enable_companion_heartbeat || !fc_link_ || !fc_link_->isOpen()) {
        return;
    }
    if (has_last_companion_hb_ &&
        (now_mono_ms - last_companion_hb_ms_) < kCompanionHeartbeatIntervalMs) {
        return;
    }

    mavlink_heartbeat_t hb{};
    hb.custom_mode = 0U;
    hb.type = MAV_TYPE_ONBOARD_CONTROLLER;
    hb.autopilot = MAV_AUTOPILOT_INVALID;
    hb.base_mode = 0U;
    hb.system_status = MAV_STATE_ACTIVE;

    mavlink_message_t msg{};
    mavlink_msg_heartbeat_encode_status(
        config_.companion_sysid,
        config_.companion_compid,
        &tx_status_,
        &msg,
        &hb);

    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire_buf{};
    const std::uint16_t wire_len = mavlink_msg_to_send_buffer(wire_buf.data(), &msg);
    if (wire_len == 0U) {
        return;
    }
    const std::span<const std::uint8_t> wire_span(wire_buf.data(), wire_len);
    if (!writePacketBytes(fc_link_.get(), &fc_ctx_, wire_span)) {
        scheduleFcReconnect(now_mono_ms);
        return;
    }
    ++tx_packets_;
    last_companion_hb_ms_ = now_mono_ms;
    has_last_companion_hb_ = true;

    (void)writePacketBytes(gcs_link_.get(), &gcs_ctx_, wire_span);
}

void MavlinkRouter::trackVehicleSeq(std::uint8_t seq) noexcept {
    if (!has_last_vehicle_seq_) {
        last_vehicle_seq_ = seq;
        has_last_vehicle_seq_ = true;
    } else if (seq != last_vehicle_seq_) {
        const auto dropped =
            static_cast<std::uint8_t>((256U + seq - last_vehicle_seq_ - 1U) & 0xFFU);
        dropped_packets_ += dropped;
        last_vehicle_seq_ = seq;
    }
    ++vehicle_rx_packets_;
}

void MavlinkRouter::pruneRxWindow(std::int64_t now_mono_ms) noexcept {
    const std::int64_t cutoff = now_mono_ms - 1000;
    while (!rx_window_ms_.empty() && rx_window_ms_.front() < cutoff) {
        rx_window_ms_.pop_front();
    }
}

template <typename Handler>
bool MavlinkRouter::drainLinkPackets(IByteLink* link, LinkParserContext& ctx, Handler&& on_packet) {
    if (link == nullptr || !link->isOpen()) {
        return true;
    }

    std::array<std::uint8_t, kReadChunkBytes> buf{};
    std::string err;
    std::size_t total_read = 0;

    for (std::size_t iter = 0;
         iter < kMaxReadIterationsPerStep && total_read < kMaxReadBytesPerStep;
         ++iter) {
        if (!link->isOpen()) {
            break;
        }
        const std::ptrdiff_t n = link->readSome(buf, err);
        if (n < 0) {
            link->close();
            ctx = LinkParserContext{};
            return false;
        }
        if (n == 0) {
            break;
        }

        total_read += static_cast<std::size_t>(n);
        for (std::ptrdiff_t i = 0; i < n; ++i) {
            mavlink_message_t decoded{};
            mavlink_status_t out_status{};
            const std::uint8_t res = mavlink_parse_char_buffer(
                &ctx.rx_msg,
                &ctx.rx_status,
                buf[static_cast<std::size_t>(i)],
                &decoded,
                &out_status);
            if (res == static_cast<std::uint8_t>(MAVLINK_FRAMING_OK)) {
                on_packet(decoded);
            }
        }
    }
    return true;
}

bool MavlinkRouter::writePacketBytes(IByteLink* link,
                                     LinkParserContext* ctx,
                                     std::span<const std::uint8_t> wire_bytes) {
    if (link == nullptr || !link->isOpen() || wire_bytes.empty()) {
        return false;
    }
    std::string err;
    if (!link->writeAll(wire_bytes, err)) {
        link->close();
        if (ctx != nullptr) {
            *ctx = LinkParserContext{};
        }
        return false;
    }
    return true;
}

void MavlinkRouter::openDownstreamIfNeeded(IByteLink* link, LinkParserContext* ctx) {
    if (link != nullptr && !link->isOpen()) {
        if (link->open() && link->isOpen() && ctx != nullptr) {
            *ctx = LinkParserContext{};
        }
    }
}

} // namespace sar::bridge
