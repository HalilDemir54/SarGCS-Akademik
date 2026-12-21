#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "sar_bridge/bridge_config.hpp"
#include "sar_bridge/link.hpp"
#include "sar_bridge/mavlink_headers.hpp"
#include "sar_bridge/mavlink_router.hpp"

namespace {

using sar::bridge::BridgeConfig;
using sar::bridge::IByteLink;
using sar::bridge::LinkState;
using sar::bridge::MavlinkRouter;
using sar::bridge::RouterStats;

class MockByteLink final : public IByteLink {
public:
    explicit MockByteLink(std::string name, bool initially_open = false)
        : name_(std::move(name)),
          open_(initially_open),
          state_(initially_open ? LinkState::Connected : LinkState::Disconnected) {}

    [[nodiscard]] bool open() override {
        ++open_calls_;
        if (fail_open_) {
            open_ = false;
            state_ = LinkState::Error;
            return false;
        }
        open_ = true;
        state_ = LinkState::Connected;
        return true;
    }

    void close() override {
        ++close_calls_;
        open_ = false;
        state_ = LinkState::Disconnected;
    }

    [[nodiscard]] bool isOpen() const noexcept override {
        return open_;
    }

    [[nodiscard]] LinkState state() const noexcept override {
        return state_;
    }

    [[nodiscard]] std::string description() const override {
        return name_;
    }

    [[nodiscard]] std::ptrdiff_t readSome(std::span<std::uint8_t> out,
                                          std::string& error_out) override {
        if (!open_) {
            error_out = "link not open";
            return -1;
        }
        if (fail_next_read_) {
            fail_next_read_ = false;
            error_out = "simulated read failure";
            state_ = LinkState::Error;
            return -1;
        }
        if (rx_chunks_.empty()) {
            return 0;
        }

        auto& front = rx_chunks_.front();
        const std::size_t n = std::min(out.size(), front.size());
        std::copy_n(front.begin(), n, out.begin());
        if (n == front.size()) {
            rx_chunks_.pop_front();
        } else {
            front.erase(front.begin(), front.begin() + static_cast<std::ptrdiff_t>(n));
        }
        return static_cast<std::ptrdiff_t>(n);
    }

    [[nodiscard]] bool writeAll(std::span<const std::uint8_t> data,
                                std::string& error_out) override {
        if (!open_) {
            error_out = "link not open";
            return false;
        }
        if (fail_next_write_) {
            fail_next_write_ = false;
            error_out = "simulated write failure";
            state_ = LinkState::Error;
            return false;
        }
        tx_frames_.emplace_back(data.begin(), data.end());
        return true;
    }

    void setFailOpen(bool fail) noexcept { fail_open_ = fail; }
    void setFailNextRead(bool fail) noexcept { fail_next_read_ = fail; }
    void setFailNextWrite(bool fail) noexcept { fail_next_write_ = fail; }

    void enqueueRxChunk(std::vector<std::uint8_t> chunk) {
        if (!chunk.empty()) {
            rx_chunks_.push_back(std::move(chunk));
        }
    }

    void enqueueRxSplit(std::span<const std::uint8_t> bytes, std::size_t chunk_size) {
        const std::size_t step = std::max<std::size_t>(1, chunk_size);
        for (std::size_t offset = 0; offset < bytes.size(); offset += step) {
            const std::size_t count = std::min(step, bytes.size() - offset);
            rx_chunks_.emplace_back(bytes.begin() + static_cast<std::ptrdiff_t>(offset),
                                    bytes.begin() + static_cast<std::ptrdiff_t>(offset + count));
        }
    }

    [[nodiscard]] int openCalls() const noexcept { return open_calls_; }
    [[nodiscard]] int closeCalls() const noexcept { return close_calls_; }
    [[nodiscard]] const std::vector<std::vector<std::uint8_t>>& txFrames() const noexcept {
        return tx_frames_;
    }
    void clearTxFrames() { tx_frames_.clear(); }

private:
    std::string name_;
    bool open_{false};
    LinkState state_{LinkState::Disconnected};
    bool fail_open_{false};
    bool fail_next_read_{false};
    bool fail_next_write_{false};
    int open_calls_{0};
    int close_calls_{0};
    std::deque<std::vector<std::uint8_t>> rx_chunks_;
    std::vector<std::vector<std::uint8_t>> tx_frames_;
};

[[nodiscard]] std::vector<std::uint8_t> serializeMessage(const mavlink_message_t& msg) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buf{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &msg);
    return std::vector<std::uint8_t>(buf.begin(), buf.begin() + len);
}

[[nodiscard]] std::vector<mavlink_message_t> decodeAndVerifyExactFrames(
    const std::vector<std::vector<std::uint8_t>>& frames) {
    std::vector<mavlink_message_t> decoded_list;
    for (const auto& frame : frames) {
        EXPECT_FALSE(frame.empty());
        if (frame.empty()) {
            continue;
        }
        mavlink_message_t rx_buf{};
        mavlink_status_t rx_status{};
        mavlink_message_t decoded{};
        mavlink_status_t out_status{};
        bool completed_early = false;
        std::uint8_t last_res = 0;
        for (std::size_t i = 0; i < frame.size(); ++i) {
            const std::uint8_t res = mavlink_parse_char_buffer(
                &rx_buf, &rx_status, frame[i], &decoded, &out_status);
            if (i + 1 < frame.size() && res != 0) {
                completed_early = true;
            }
            if (i + 1 == frame.size()) {
                last_res = res;
            }
        }
        EXPECT_FALSE(completed_early) << "writeAll frame contained multiple or trailing bytes";
        EXPECT_EQ(last_res, static_cast<std::uint8_t>(MAVLINK_FRAMING_OK))
            << "writeAll frame was not a single complete valid MAVLink packet";
        if (!completed_early && last_res == static_cast<std::uint8_t>(MAVLINK_FRAMING_OK)) {
            decoded_list.push_back(decoded);
        }
    }
    return decoded_list;
}

[[nodiscard]] mavlink_message_t makeHeartbeat(std::uint8_t sysid,
                                              std::uint8_t compid,
                                              mavlink_status_t& status,
                                              std::uint8_t type,
                                              std::uint8_t autopilot,
                                              std::uint8_t seq = 0,
                                              bool override_seq = false) {
    mavlink_heartbeat_t hb{};
    hb.type = type;
    hb.autopilot = autopilot;
    hb.base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    hb.custom_mode = 5;
    hb.system_status = MAV_STATE_ACTIVE;
    if (override_seq) {
        status.current_tx_seq = seq;
    }
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_encode_status(sysid, compid, &status, &msg, &hb);
    return msg;
}

[[nodiscard]] mavlink_message_t makeGlobalPositionInt(std::uint8_t sysid,
                                                      std::uint8_t compid,
                                                      mavlink_status_t& status,
                                                      std::uint32_t time_boot_ms,
                                                      std::int32_t lat_e7,
                                                      std::int32_t lon_e7,
                                                      std::int32_t rel_alt_mm,
                                                      std::uint16_t hdg_cdeg) {
    mavlink_message_t msg{};
    mavlink_msg_global_position_int_pack_status(
        sysid, compid, &status, &msg,
        time_boot_ms, lat_e7, lon_e7, rel_alt_mm + 50000, rel_alt_mm,
        100, -50, 0, hdg_cdeg);
    return msg;
}

[[nodiscard]] mavlink_message_t makeAttitude(std::uint8_t sysid,
                                             std::uint8_t compid,
                                             mavlink_status_t& status,
                                             std::uint32_t time_boot_ms,
                                             float roll_rad,
                                             float pitch_rad,
                                             float yaw_rad,
                                             std::uint8_t seq = 0,
                                             bool override_seq = false) {
    if (override_seq) {
        status.current_tx_seq = seq;
    }
    mavlink_message_t msg{};
    mavlink_msg_attitude_pack_status(
        sysid, compid, &status, &msg,
        time_boot_ms, roll_rad, pitch_rad, yaw_rad, 0.0f, 0.0f, 0.0f);
    return msg;
}

[[nodiscard]] mavlink_message_t makeCommandLong(std::uint8_t sysid,
                                                std::uint8_t compid,
                                                mavlink_status_t& status,
                                                std::uint16_t command,
                                                float p1 = 0.0f) {
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack_status(
        sysid, compid, &status, &msg,
        1, 1, command, 0, p1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    return msg;
}

[[nodiscard]] mavlink_message_t makeParamSet(std::uint8_t sysid,
                                             std::uint8_t compid,
                                             mavlink_status_t& status,
                                             const char* param_id,
                                             float value) {
    mavlink_message_t msg{};
    mavlink_msg_param_set_pack_status(
        sysid, compid, &status, &msg,
        1, 1, param_id, value, MAV_PARAM_TYPE_REAL32);
    return msg;
}

TEST(MavlinkRouterTest, RoutesFragmentedFcTelemetryAtPacketBoundariesAndFeedsBuffer) {
    BridgeConfig cfg{};
    cfg.vision_read_only = true;
    cfg.enable_companion_heartbeat = true;

    auto fc = std::make_unique<MockByteLink>("fc");
    auto gcs = std::make_unique<MockByteLink>("gcs");
    auto vision = std::make_unique<MockByteLink>("vision");
    auto extra = std::make_unique<MockByteLink>("extra");

    auto* fc_ptr = fc.get();
    auto* gcs_ptr = gcs.get();
    auto* vision_ptr = vision.get();
    auto* extra_ptr = extra.get();

    std::vector<std::unique_ptr<IByteLink>> extras;
    extras.push_back(std::move(extra));

    MavlinkRouter router(cfg, std::move(fc), std::move(gcs), std::move(vision), std::move(extras));

    mavlink_status_t fc_tx_status{};
    const auto hb = serializeMessage(makeHeartbeat(
        1, 1, fc_tx_status, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    const auto gpos = serializeMessage(makeGlobalPositionInt(
        1, 1, fc_tx_status, 5000, 409051250, 292777440, 32400, 13520));
    const auto att = serializeMessage(makeAttitude(
        1, 1, fc_tx_status, 5010, -0.08726646f, 0.034906585f, 2.3561945f));

    std::vector<std::uint8_t> fc_stream;
    fc_stream.insert(fc_stream.end(), hb.begin(), hb.end());
    fc_stream.insert(fc_stream.end(), gpos.begin(), gpos.end());
    fc_stream.insert(fc_stream.end(), att.begin(), att.end());

    mavlink_status_t gcs_tx_status{};
    const auto gcs_cmd = serializeMessage(makeCommandLong(
        255, MAV_COMP_ID_MISSIONPLANNER, gcs_tx_status, MAV_CMD_COMPONENT_ARM_DISARM, 1.0f));

    mavlink_status_t vision_tx_status{};
    const auto vision_cmd = serializeMessage(makeCommandLong(
        42, MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY, vision_tx_status, MAV_CMD_DO_SET_MODE, 4.0f));

    // Interleave partial slices across FC, GCS, and Vision simultaneously.
    const std::size_t fc_split = fc_stream.size() / 2;
    const std::size_t gcs_split = gcs_cmd.size() / 2;
    const std::size_t vision_split = vision_cmd.size() / 2;

    fc_ptr->enqueueRxSplit(std::span<const std::uint8_t>(fc_stream).first(fc_split), 3);
    gcs_ptr->enqueueRxChunk(std::vector<std::uint8_t>(
        gcs_cmd.begin(), gcs_cmd.begin() + static_cast<std::ptrdiff_t>(gcs_split)));
    vision_ptr->enqueueRxChunk(std::vector<std::uint8_t>(
        vision_cmd.begin(), vision_cmd.begin() + static_cast<std::ptrdiff_t>(vision_split)));

    router.step(1000);

    // Finish remaining byte fragments in next step.
    fc_ptr->enqueueRxSplit(std::span<const std::uint8_t>(fc_stream).subspan(fc_split), 3);
    gcs_ptr->enqueueRxChunk(std::vector<std::uint8_t>(
        gcs_cmd.begin() + static_cast<std::ptrdiff_t>(gcs_split), gcs_cmd.end()));
    vision_ptr->enqueueRxChunk(std::vector<std::uint8_t>(
        vision_cmd.begin() + static_cast<std::ptrdiff_t>(vision_split), vision_cmd.end()));

    router.step(1010);

    const auto gcs_msgs = decodeAndVerifyExactFrames(gcs_ptr->txFrames());
    const auto vision_msgs = decodeAndVerifyExactFrames(vision_ptr->txFrames());
    const auto extra_msgs = decodeAndVerifyExactFrames(extra_ptr->txFrames());
    const auto fc_msgs = decodeAndVerifyExactFrames(fc_ptr->txFrames());

    // Vision and extra_out must receive the exact 3 FC packets.
    ASSERT_EQ(vision_msgs.size(), 3U);
    EXPECT_EQ(vision_msgs[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(vision_msgs[1].msgid, MAVLINK_MSG_ID_GLOBAL_POSITION_INT);
    EXPECT_EQ(vision_msgs[2].msgid, MAVLINK_MSG_ID_ATTITUDE);

    ASSERT_EQ(extra_msgs.size(), 3U);
    EXPECT_EQ(extra_msgs[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(extra_msgs[1].msgid, MAVLINK_MSG_ID_GLOBAL_POSITION_INT);
    EXPECT_EQ(extra_msgs[2].msgid, MAVLINK_MSG_ID_ATTITUDE);

    // GCS receives the 3 FC packets plus 1 companion heartbeat.
    std::vector<std::uint32_t> gcs_vehicle_msgids;
    int gcs_companion_hbs = 0;
    for (const auto& m : gcs_msgs) {
        if (m.sysid == cfg.companion_sysid && m.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            ++gcs_companion_hbs;
        } else {
            gcs_vehicle_msgids.push_back(m.msgid);
        }
    }
    EXPECT_EQ(gcs_companion_hbs, 1);
    ASSERT_EQ(gcs_vehicle_msgids.size(), 3U);
    EXPECT_EQ(gcs_vehicle_msgids[0], MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(gcs_vehicle_msgids[1], MAVLINK_MSG_ID_GLOBAL_POSITION_INT);
    EXPECT_EQ(gcs_vehicle_msgids[2], MAVLINK_MSG_ID_ATTITUDE);

    // FC receives companion HB + GCS COMMAND_LONG, NEVER the Vision COMMAND_LONG.
    ASSERT_EQ(fc_msgs.size(), 2U);
    EXPECT_EQ(fc_msgs[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(fc_msgs[0].sysid, cfg.companion_sysid);
    EXPECT_EQ(fc_msgs[1].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
    EXPECT_EQ(fc_msgs[1].sysid, 255U);

    // TelemetryBuffer must be populated with synced pose from the locked vehicle.
    const auto pose_res = router.telemetryBuffer().queryPoseAt(1010);
    ASSERT_TRUE(pose_res.ok()) << pose_res.error.message;
    EXPECT_NEAR(pose_res.value->pose.lat_deg, 40.905125, 1e-7);
    EXPECT_NEAR(pose_res.value->pose.lon_deg, 29.277744, 1e-7);
    EXPECT_NEAR(pose_res.value->pose.rel_alt_m, 32.4, 1e-4);
    EXPECT_NEAR(pose_res.value->pose.roll_deg, -5.0, 1e-2);
    EXPECT_NEAR(pose_res.value->pose.pitch_deg, 2.0, 1e-2);
    EXPECT_NEAR(pose_res.value->pose.yaw_deg, 135.0, 1e-2);

    const RouterStats st = router.stats(1010);
    EXPECT_TRUE(st.fc_connected);
    EXPECT_TRUE(st.mavlink_ok);
    EXPECT_EQ(st.vehicle_sysid, 1U);
    EXPECT_EQ(st.vehicle_compid, 1U);
    EXPECT_EQ(st.rx_packets, 3U);
    EXPECT_EQ(st.tx_packets, 2U);
    EXPECT_EQ(st.rejected_vision_packets, 1U);
    EXPECT_DOUBLE_EQ(st.rx_hz, 3.0);
    EXPECT_GE(st.pose_buffer_size, 1U);
    EXPECT_EQ(st.uptime_ms, 10);
}

TEST(MavlinkRouterTest, EnforcesVisionReadOnlyGuardAndForwardsGcsCommandsBidirectionally) {
    // 1. Read-only vision blocks COMMAND_LONG & PARAM_SET while GCS passes cleanly.
    {
        BridgeConfig cfg{};
        cfg.vision_read_only = true;
        cfg.enable_companion_heartbeat = false;

        auto fc = std::make_unique<MockByteLink>("fc");
        auto gcs = std::make_unique<MockByteLink>("gcs");
        auto vision = std::make_unique<MockByteLink>("vision");

        auto* fc_ptr = fc.get();
        auto* gcs_ptr = gcs.get();
        auto* vision_ptr = vision.get();

        MavlinkRouter router(cfg, std::move(fc), std::move(gcs), std::move(vision));

        mavlink_status_t gcs_tx{};
        const auto gcs_cmd = serializeMessage(makeCommandLong(
            255, MAV_COMP_ID_MISSIONPLANNER, gcs_tx, MAV_CMD_NAV_RETURN_TO_LAUNCH));
        const auto gcs_param = serializeMessage(makeParamSet(
            255, MAV_COMP_ID_MISSIONPLANNER, gcs_tx, "RTL_ALT", 2500.0f));

        gcs_ptr->enqueueRxSplit(gcs_cmd, 5);
        gcs_ptr->enqueueRxSplit(gcs_param, 5);

        mavlink_status_t vision_tx{};
        const auto vis_cmd = serializeMessage(makeCommandLong(
            99, MAV_COMP_ID_ONBOARD_COMPUTER2, vision_tx, MAV_CMD_COMPONENT_ARM_DISARM, 1.0f));
        const auto vis_param = serializeMessage(makeParamSet(
            99, MAV_COMP_ID_ONBOARD_COMPUTER2, vision_tx, "ARMING_CHECK", 0.0f));

        vision_ptr->enqueueRxSplit(vis_cmd, 4);
        vision_ptr->enqueueRxSplit(vis_param, 4);

        router.step(500);

        const auto fc_msgs = decodeAndVerifyExactFrames(fc_ptr->txFrames());
        ASSERT_EQ(fc_msgs.size(), 2U);
        EXPECT_EQ(fc_msgs[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
        EXPECT_EQ(fc_msgs[0].sysid, 255U);
        EXPECT_EQ(fc_msgs[1].msgid, MAVLINK_MSG_ID_PARAM_SET);
        EXPECT_EQ(fc_msgs[1].sysid, 255U);

        const RouterStats st = router.stats(500);
        EXPECT_EQ(st.tx_packets, 2U);
        EXPECT_EQ(st.rejected_vision_packets, 2U);
    }

    // 2. Writable vision forwards COMMAND_LONG cleanly to FC.
    {
        BridgeConfig cfg{};
        cfg.vision_read_only = false;
        cfg.enable_companion_heartbeat = false;

        auto fc = std::make_unique<MockByteLink>("fc");
        auto gcs = std::make_unique<MockByteLink>("gcs");
        auto vision = std::make_unique<MockByteLink>("vision");

        auto* fc_ptr = fc.get();
        auto* vision_ptr = vision.get();

        MavlinkRouter router(cfg, std::move(fc), std::move(gcs), std::move(vision));

        mavlink_status_t vision_tx{};
        const auto vis_cmd = serializeMessage(makeCommandLong(
            99, MAV_COMP_ID_ONBOARD_COMPUTER2, vision_tx, MAV_CMD_DO_CHANGE_SPEED, 5.0f));
        vision_ptr->enqueueRxSplit(vis_cmd, 6);

        router.step(500);

        const auto fc_msgs = decodeAndVerifyExactFrames(fc_ptr->txFrames());
        ASSERT_EQ(fc_msgs.size(), 1U);
        EXPECT_EQ(fc_msgs[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
        EXPECT_EQ(fc_msgs[0].sysid, 99U);

        const RouterStats st = router.stats(500);
        EXPECT_EQ(st.tx_packets, 1U);
        EXPECT_EQ(st.rejected_vision_packets, 0U);
    }
}

TEST(MavlinkRouterTest, FiltersNonVehicleHeartbeatsTracksSeqLossAndWatchdog) {
    BridgeConfig cfg{};
    cfg.vehicle_watchdog_ms = 3000;
    cfg.companion_sysid = 42;
    cfg.companion_compid = 191;
    cfg.enable_companion_heartbeat = true;

    auto fc = std::make_unique<MockByteLink>("fc");
    auto gcs = std::make_unique<MockByteLink>("gcs");

    auto* fc_ptr = fc.get();

    MavlinkRouter router(cfg, std::move(fc), std::move(gcs));

    mavlink_status_t gcs_hb_status{};
    mavlink_status_t comp_hb_status{};
    mavlink_status_t gimbal_hb_status{};
    mavlink_status_t veh_tx_status{};

    // Non-vehicle heartbeats must NOT lock vehicle or satisfy mavlink_ok.
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        255, 190, gcs_hb_status, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID)));
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        42, 191, comp_hb_status, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID)));
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        1, 154, gimbal_hb_status, MAV_TYPE_GIMBAL, MAV_AUTOPILOT_GENERIC)));

    router.step(1000);

    {
        const RouterStats st = router.stats(1000);
        EXPECT_EQ(st.vehicle_sysid, 0U);
        EXPECT_EQ(st.vehicle_compid, 0U);
        EXPECT_EQ(st.last_vehicle_hb_age_ms, -1);
        EXPECT_FALSE(st.mavlink_ok);
        EXPECT_EQ(st.rx_packets, 3U);

        // Verify 1 Hz companion heartbeat emitted at t=1000.
        const auto fc_msgs = decodeAndVerifyExactFrames(fc_ptr->txFrames());
        ASSERT_EQ(fc_msgs.size(), 1U);
        EXPECT_EQ(fc_msgs[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
        EXPECT_EQ(fc_msgs[0].sysid, 42U);
        EXPECT_EQ(fc_msgs[0].compid, 191U);
        mavlink_heartbeat_t decoded_hb{};
        mavlink_msg_heartbeat_decode(&fc_msgs[0], &decoded_hb);
        EXPECT_EQ(decoded_hb.type, MAV_TYPE_ONBOARD_CONTROLLER);
        EXPECT_EQ(decoded_hb.autopilot, MAV_AUTOPILOT_INVALID);
    }

    // Real vehicle heartbeat (seq=0) locks sysid=1, compid=1 at t=1200.
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        1, 1, veh_tx_status, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, true)));
    router.step(1200);

    {
        const RouterStats st = router.stats(1200);
        EXPECT_EQ(st.vehicle_sysid, 1U);
        EXPECT_EQ(st.vehicle_compid, 1U);
        EXPECT_EQ(st.last_vehicle_hb_age_ms, 0);
        EXPECT_TRUE(st.mavlink_ok);
        EXPECT_EQ(st.dropped_packets, 0U);
        EXPECT_DOUBLE_EQ(st.packet_loss_pct, 0.0);
        // No second companion HB yet (only 200 ms elapsed).
        EXPECT_EQ(st.tx_packets, 1U);
    }

    // At t=2000 (1000 ms after first companion HB), second companion HB is emitted.
    // Non-vehicle GCS HB injected here must NOT refresh last_vehicle_hb_age_ms.
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        255, 190, gcs_hb_status, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID)));
    router.step(2000);

    {
        const RouterStats st = router.stats(2000);
        EXPECT_EQ(st.tx_packets, 2U);
        EXPECT_EQ(st.last_vehicle_hb_age_ms, 800);
        EXPECT_TRUE(st.mavlink_ok);
    }

    // Vehicle packet seq jump 0 -> 4 drops 3 packets (1, 2, 3).
    fc_ptr->enqueueRxChunk(serializeMessage(makeAttitude(
        1, 1, veh_tx_status, 2600, 0.0f, 0.0f, 0.5f, 4, true)));
    router.step(2600);

    {
        const RouterStats st = router.stats(2600);
        EXPECT_EQ(st.dropped_packets, 3U);
        EXPECT_GT(st.packet_loss_pct, 0.0);
        EXPECT_NEAR(st.packet_loss_pct, 60.0, 1e-6);
        // ATTITUDE does not refresh heartbeat watchdog age.
        EXPECT_EQ(st.last_vehicle_hb_age_ms, 1400);
        EXPECT_TRUE(st.mavlink_ok);
    }

    // Duplicate seq=4 must NOT count as 255 dropped packets.
    fc_ptr->enqueueRxChunk(serializeMessage(makeAttitude(
        1, 1, veh_tx_status, 2700, 0.0f, 0.0f, 0.6f, 4, true)));
    router.step(2700);
    EXPECT_EQ(router.stats(2700).dropped_packets, 3U);

    // Watchdog boundary: 1200 + 3000 = 4200 is still OK; 4201 expires.
    router.step(4200);
    EXPECT_TRUE(router.stats(4200).mavlink_ok);
    EXPECT_EQ(router.stats(4200).last_vehicle_hb_age_ms, 3000);

    router.step(4201);
    EXPECT_FALSE(router.stats(4201).mavlink_ok);
    EXPECT_EQ(router.stats(4201).last_vehicle_hb_age_ms, 3001);
    EXPECT_DOUBLE_EQ(router.stats(4201).rx_hz, 0.0);
}

TEST(MavlinkRouterTest, ReconnectsFailedUpstreamWithBoundedExponentialBackoff) {
    BridgeConfig cfg{};
    cfg.enable_companion_heartbeat = false;

    auto fc = std::make_unique<MockByteLink>("fc");
    auto gcs = std::make_unique<MockByteLink>("gcs");
    auto* fc_ptr = fc.get();
    auto* gcs_ptr = gcs.get();
    fc_ptr->setFailOpen(true);

    MavlinkRouter router(cfg, std::move(fc), std::move(gcs));
    EXPECT_FALSE(router.config().enable_companion_heartbeat);

    // t=0: initial open attempt fails, schedules +500 ms.
    router.step(0);
    EXPECT_EQ(fc_ptr->openCalls(), 1);
    EXPECT_FALSE(router.stats(0).fc_connected);
    EXPECT_EQ(router.stats(0).fc_reconnect_attempts, 0U);

    // Must not spin before backoff expires.
    router.step(499);
    EXPECT_EQ(fc_ptr->openCalls(), 1);

    // t=500: retry #1 fails -> schedules +1000 ms (t=1500).
    router.step(500);
    EXPECT_EQ(fc_ptr->openCalls(), 2);
    EXPECT_EQ(router.stats(500).fc_reconnect_attempts, 1U);

    router.step(1499);
    EXPECT_EQ(fc_ptr->openCalls(), 2);

    // t=1500: retry #2 fails -> schedules +2000 ms (t=3500).
    router.step(1500);
    EXPECT_EQ(fc_ptr->openCalls(), 3);
    EXPECT_EQ(router.stats(1500).fc_reconnect_attempts, 2U);

    router.step(3499);
    EXPECT_EQ(fc_ptr->openCalls(), 3);

    // t=3500: retry #3 fails -> schedules +4000 ms (t=7500).
    router.step(3500);
    EXPECT_EQ(fc_ptr->openCalls(), 4);
    EXPECT_EQ(router.stats(3500).fc_reconnect_attempts, 3U);

    router.step(7499);
    EXPECT_EQ(fc_ptr->openCalls(), 4);

    // t=7500: retry #4 fails -> capped at +5000 ms (t=12500).
    router.step(7500);
    EXPECT_EQ(fc_ptr->openCalls(), 5);
    EXPECT_EQ(router.stats(7500).fc_reconnect_attempts, 4U);

    router.step(12499);
    EXPECT_EQ(fc_ptr->openCalls(), 5);

    // t=12500: retry #5 fails -> still capped at +5000 ms (t=17500).
    router.step(12500);
    EXPECT_EQ(fc_ptr->openCalls(), 6);
    EXPECT_EQ(router.stats(12500).fc_reconnect_attempts, 5U);

    router.step(17499);
    EXPECT_EQ(fc_ptr->openCalls(), 6);

    // t=17500: upstream recovers -> backoff resets to 500 ms.
    fc_ptr->setFailOpen(false);
    router.step(17500);
    EXPECT_EQ(fc_ptr->openCalls(), 7);
    EXPECT_TRUE(router.stats(17500).fc_connected);
    EXPECT_EQ(router.stats(17500).fc_reconnect_attempts, 6U);

    // Active connection fails on readSome < 0 -> closes and backs off 500 ms.
    fc_ptr->setFailNextRead(true);
    router.step(18000);
    EXPECT_FALSE(router.stats(18000).fc_connected);
    EXPECT_FALSE(router.stats(18000).mavlink_ok);
    EXPECT_EQ(fc_ptr->closeCalls(), 1);

    router.step(18499);
    EXPECT_EQ(fc_ptr->openCalls(), 7);

    // Auto-reconnects cleanly after 500 ms and receives telemetry.
    mavlink_status_t veh_tx{};
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        1, 1, veh_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA)));
    router.step(18500);
    EXPECT_EQ(fc_ptr->openCalls(), 8);
    EXPECT_TRUE(router.stats(18500).fc_connected);
    EXPECT_TRUE(router.stats(18500).mavlink_ok);
    EXPECT_EQ(router.stats(18500).fc_reconnect_attempts, 7U);

    // Permanent writeAll failure on FC also triggers clean close + backoff reconnect.
    mavlink_status_t gcs_tx{};
    gcs_ptr->enqueueRxChunk(serializeMessage(makeCommandLong(
        255, MAV_COMP_ID_MISSIONPLANNER, gcs_tx, MAV_CMD_NAV_RETURN_TO_LAUNCH)));
    fc_ptr->setFailNextWrite(true);
    router.step(18600);
    EXPECT_FALSE(router.stats(18600).fc_connected);
    EXPECT_EQ(fc_ptr->closeCalls(), 2);
    EXPECT_EQ(router.stats(18600).tx_packets, 0U);

    router.step(19099);
    EXPECT_EQ(fc_ptr->openCalls(), 8);
    router.step(19100);
    EXPECT_EQ(fc_ptr->openCalls(), 9);
    EXPECT_TRUE(router.stats(19100).fc_connected);
}

TEST(MavlinkRouterTest, ExtraOutLinksForwardTelemetryAndCommandsBidirectionally) {
    BridgeConfig cfg{};
    cfg.enable_companion_heartbeat = false;

    auto fc = std::make_unique<MockByteLink>("fc", true);
    auto gcs = std::make_unique<MockByteLink>("gcs", true);
    auto extra = std::make_unique<MockByteLink>("extra_rf_or_tailscale", true);
    MockByteLink* fc_ptr = fc.get();
    MockByteLink* gcs_ptr = gcs.get();
    MockByteLink* extra_ptr = extra.get();

    std::vector<std::unique_ptr<IByteLink>> extras;
    extras.push_back(std::move(extra));

    MavlinkRouter router(cfg, std::move(fc), std::move(gcs), nullptr, std::move(extras));

    // FC -> both GCS and extra link (e.g., Tailscale UDP or future RF serial)
    mavlink_status_t veh_tx{};
    fc_ptr->enqueueRxChunk(serializeMessage(makeHeartbeat(
        1, 1, veh_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA)));

    // Extra link -> FC (bidirectional command forwarding)
    mavlink_status_t extra_tx{};
    extra_ptr->enqueueRxChunk(serializeMessage(makeCommandLong(
        255, MAV_COMP_ID_MISSIONPLANNER, extra_tx, MAV_CMD_NAV_RETURN_TO_LAUNCH)));

    router.step(1000);

    const auto gcs_rx = decodeAndVerifyExactFrames(gcs_ptr->txFrames());
    const auto extra_rx = decodeAndVerifyExactFrames(extra_ptr->txFrames());
    const auto fc_rx = decodeAndVerifyExactFrames(fc_ptr->txFrames());

    ASSERT_EQ(gcs_rx.size(), 1U);
    EXPECT_EQ(gcs_rx[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    ASSERT_EQ(extra_rx.size(), 1U);
    EXPECT_EQ(extra_rx[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    ASSERT_EQ(fc_rx.size(), 1U);
    EXPECT_EQ(fc_rx[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
    EXPECT_EQ(router.stats(1000).tx_packets, 1U);
}

} // namespace
