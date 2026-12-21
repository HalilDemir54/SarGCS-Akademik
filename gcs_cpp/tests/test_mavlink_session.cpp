#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include <QByteArray>
#include <QList>
#include <QSignalSpy>
#include <QString>
#include <QTest>

#include <gtest/gtest.h>

#include "core/comms/transport.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/vehicle_state.hpp"

namespace {

using sar::gcs::ArduCopterMode;
using sar::gcs::GpsFixType;
using sar::gcs::IMavlinkTransport;
using sar::gcs::LinkState;
using sar::gcs::MavlinkSession;
using sar::gcs::StatusLogEntry;
using sar::gcs::TransportConfig;
using sar::gcs::VehicleState;

class FakeTransport final : public IMavlinkTransport {
public:
    explicit FakeTransport(bool initially_open = true, QObject* parent = nullptr)
        : IMavlinkTransport(parent)
        , open_(initially_open) {}

    bool open(const TransportConfig&) override {
        open_ = true;
        emit connectionStateChanged(true, description());
        return true;
    }

    void close() override {
        if (!open_) {
            return;
        }
        open_ = false;
        emit connectionStateChanged(false, QStringLiteral("Fake closed"));
    }

    bool sendBytes(const QByteArray& data) override {
        if (!open_) {
            return false;
        }
        sent_frames_.push_back(data);
        sent_stream_.append(data);
        return true;
    }

    [[nodiscard]] bool isOpen() const override {
        return open_;
    }

    [[nodiscard]] QString description() const override {
        return QStringLiteral("FakeTransport");
    }

    void simulateReceive(const QByteArray& data) {
        emit bytesReceived(data);
    }

    void clearSent() {
        sent_frames_.clear();
        sent_stream_.clear();
    }

    [[nodiscard]] const QList<QByteArray>& sentFrames() const noexcept {
        return sent_frames_;
    }

    [[nodiscard]] std::vector<mavlink_message_t> decodeSentMessages() const {
        std::vector<mavlink_message_t> out;
        mavlink_message_t rx_msg{};
        mavlink_status_t rx_status{};
        mavlink_message_t out_msg{};
        mavlink_status_t out_status{};
        for (const char ch : sent_stream_) {
            const auto byte = static_cast<std::uint8_t>(ch);
            if (mavlink_parse_char_buffer(&rx_msg, &rx_status, byte, &out_msg, &out_status) != 0) {
                out.push_back(out_msg);
            }
        }
        return out;
    }

private:
    bool open_{true};
    QList<QByteArray> sent_frames_;
    QByteArray sent_stream_;
};

QByteArray serializeMavlink(const mavlink_message_t& msg) {
    std::uint8_t buf[MAVLINK_MAX_PACKET_LEN]{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return QByteArray(reinterpret_cast<const char*>(buf), static_cast<qsizetype>(len));
}

QByteArray makeHeartbeat(std::uint32_t sysid,
                         std::uint8_t compid,
                         mavlink_status_t& tx_status,
                         std::uint8_t type,
                         std::uint8_t autopilot,
                         std::uint8_t base_mode = 0,
                         std::uint32_t custom_mode = 0,
                         std::uint8_t system_status = MAV_STATE_ACTIVE) {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_status(
        sysid, compid, &tx_status, &msg, type, autopilot, base_mode, custom_mode, system_status);
    return serializeMavlink(msg);
}

TEST(MavlinkSessionTest, ParsesTelemetryMessagesAndUpdatesVehicleState) {
    FakeTransport transport(true);
    MavlinkSession session;
    QSignalSpy link_spy(&session, &MavlinkSession::linkStateChanged);
    QSignalSpy state_spy(&session, &MavlinkSession::vehicleStateChanged);
    QSignalSpy status_spy(&session, &MavlinkSession::statusTextReceived);
    QSignalSpy param_spy(&session, &MavlinkSession::paramValueReceived);
    QSignalSpy mission_spy(&session, &MavlinkSession::missionRawMessageReceived);
    QSignalSpy sample_spy(&session, &MavlinkSession::telemetrySampleReady);

    ASSERT_TRUE(link_spy.isValid());
    ASSERT_TRUE(state_spy.isValid());
    ASSERT_TRUE(status_spy.isValid());
    ASSERT_TRUE(param_spy.isValid());
    ASSERT_TRUE(mission_spy.isValid());
    ASSERT_TRUE(sample_spy.isValid());

    session.attachTransport(&transport);
    EXPECT_EQ(session.linkState(), LinkState::Connecting);
    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.targetComponentId(), 0U);

    mavlink_status_t tx{};

    // 1. HEARTBEAT: RTL (6), ARMED, CRITICAL failsafe
    transport.simulateReceive(makeHeartbeat(
        1,
        MAV_COMP_ID_AUTOPILOT1,
        tx,
        MAV_TYPE_QUADROTOR,
        MAV_AUTOPILOT_ARDUPILOTMEGA,
        MAV_MODE_FLAG_SAFETY_ARMED | MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        6U,
        MAV_STATE_CRITICAL));

    EXPECT_EQ(session.linkState(), LinkState::Connected);
    EXPECT_EQ(session.targetSystemId(), 1U);
    EXPECT_EQ(session.targetComponentId(), static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
    EXPECT_TRUE(session.vehicleState().armed);
    EXPECT_TRUE(session.vehicleState().failsafe_active);
    EXPECT_EQ(session.vehicleState().custom_mode, 6U);
    EXPECT_EQ(session.vehicleState().flight_mode, ArduCopterMode::Rtl);

    // 2. VFR_HUD before ATTITUDE provides fallback yaw_deg
    {
        mavlink_message_t msg{};
        mavlink_msg_vfr_hud_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, 9.5f, 11.25f, 135, 50, 120.0f, 1.75f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_NEAR(session.vehicleState().airspeed_mps, 9.5, 1e-4);
    EXPECT_NEAR(session.vehicleState().groundspeed_mps, 11.25, 1e-4);
    EXPECT_NEAR(session.vehicleState().climbrate_mps, 1.75, 1e-4);
    EXPECT_NEAR(session.vehicleState().yaw_deg, 135.0, 1e-4);

    // 3. ATTITUDE: negative yaw (-pi/2 rad) wraps to [0, 360) -> 270 deg
    {
        constexpr float kPi = 3.14159265358979323846f;
        mavlink_message_t msg{};
        mavlink_msg_attitude_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, 1000U, 0.25f, -0.15f, -kPi / 2.0f, 0.0f, 0.0f, 0.0f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_NEAR(session.vehicleState().roll_deg, 14.323944878, 1e-3);
    EXPECT_NEAR(session.vehicleState().pitch_deg, -8.594366927, 1e-3);
    EXPECT_NEAR(session.vehicleState().yaw_deg, 270.0, 1e-3);
    EXPECT_GE(session.vehicleState().yaw_deg, 0.0);
    EXPECT_LT(session.vehicleState().yaw_deg, 360.0);

    // VFR_HUD after ATTITUDE must NOT overwrite ATTITUDE yaw_deg
    {
        mavlink_message_t msg{};
        mavlink_msg_vfr_hud_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, 12.0f, 14.5f, 45, 65, 140.0f, -0.5f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_NEAR(session.vehicleState().airspeed_mps, 12.0, 1e-4);
    EXPECT_NEAR(session.vehicleState().groundspeed_mps, 14.5, 1e-4);
    EXPECT_NEAR(session.vehicleState().climbrate_mps, -0.5, 1e-4);
    EXPECT_NEAR(session.vehicleState().yaw_deg, 270.0, 1e-3);

    // 4. GLOBAL_POSITION_INT -> default home coordinates + telemetrySampleReady
    {
        mavlink_message_t msg{};
        mavlink_msg_global_position_int_pack_status(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &msg,
            2000U,
            409051250,
            292777440,
            125500,
            45200,
            100,
            200,
            -250,
            27000U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_DOUBLE_EQ(session.vehicleState().position.lat_deg, 40.905125);
    EXPECT_DOUBLE_EQ(session.vehicleState().position.lon_deg, 29.277744);
    EXPECT_DOUBLE_EQ(session.vehicleState().amsl_alt_m, 125.5);
    EXPECT_DOUBLE_EQ(session.vehicleState().rel_alt_m, 45.2);
    EXPECT_DOUBLE_EQ(session.vehicleState().climbrate_mps, 2.5);
    EXPECT_EQ(sample_spy.count(), 1);

    // 5. GPS_RAW_INT (including UINT16_MAX/UINT8_MAX unknown sentinels)
    {
        mavlink_message_t msg{};
        mavlink_msg_gps_raw_int_pack_status(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &msg,
            3000ULL,
            GPS_FIX_TYPE_3D_FIX,
            409051250,
            292777440,
            125500,
            UINT16_MAX,
            UINT16_MAX,
            1000U,
            18000U,
            UINT8_MAX,
            125500,
            100U,
            150U,
            50U,
            100U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_EQ(session.vehicleState().gps_fix, GpsFixType::Fix3D);
    EXPECT_EQ(session.vehicleState().satellites_visible, 0U);
    EXPECT_DOUBLE_EQ(session.vehicleState().gps_hdop, 99.9);

    {
        mavlink_message_t msg{};
        mavlink_msg_gps_raw_int_pack_status(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &msg,
            3100ULL,
            GPS_FIX_TYPE_3D_FIX,
            409051250,
            292777440,
            125500,
            95U,
            120U,
            1000U,
            18000U,
            14U,
            125500,
            100U,
            150U,
            50U,
            100U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_EQ(session.vehicleState().gps_fix, GpsFixType::Fix3D);
    EXPECT_EQ(session.vehicleState().satellites_visible, 14U);
    EXPECT_DOUBLE_EQ(session.vehicleState().gps_hdop, 0.95);

    // 6. SYS_STATUS (including unknown voltage/current sentinels)
    {
        mavlink_message_t msg{};
        mavlink_msg_sys_status_pack_status(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &msg,
            0U,
            0U,
            0U,
            250U,
            UINT16_MAX,
            -1,
            -1,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_DOUBLE_EQ(session.vehicleState().battery_v, 0.0);
    EXPECT_DOUBLE_EQ(session.vehicleState().battery_a, 0.0);
    EXPECT_EQ(session.vehicleState().battery_pct, -1);

    {
        mavlink_message_t msg{};
        mavlink_msg_sys_status_pack_status(
            1,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &msg,
            0U,
            0U,
            0U,
            250U,
            15800U,
            1450,
            78,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    EXPECT_DOUBLE_EQ(session.vehicleState().battery_v, 15.8);
    EXPECT_DOUBLE_EQ(session.vehicleState().battery_a, 14.5);
    EXPECT_EQ(session.vehicleState().battery_pct, 78);

    // 7. STATUSTEXT (50-char null-safe: both null-terminated and full 50-char non-null-terminated)
    {
        constexpr char kStatusMsg[] = "PreArm: Ready to fly";
        char text_buf[50]{};
        std::memcpy(text_buf, kStatusMsg, sizeof(kStatusMsg));
        mavlink_message_t msg{};
        mavlink_msg_statustext_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, MAV_SEVERITY_INFO, text_buf, 0U, 0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        char full_buf[50];
        std::memset(full_buf, 'X', sizeof(full_buf));
        mavlink_message_t msg{};
        mavlink_msg_statustext_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, MAV_SEVERITY_WARNING, full_buf, 0U, 0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    ASSERT_EQ(status_spy.count(), 2);
    const auto entry = status_spy.at(0).at(0).value<StatusLogEntry>();
    EXPECT_EQ(entry.severity, static_cast<std::uint8_t>(MAV_SEVERITY_INFO));
    EXPECT_EQ(entry.text, QStringLiteral("PreArm: Ready to fly"));
    const auto full_entry = status_spy.at(1).at(0).value<StatusLogEntry>();
    EXPECT_EQ(full_entry.severity, static_cast<std::uint8_t>(MAV_SEVERITY_WARNING));
    EXPECT_EQ(full_entry.text, QString(50, QLatin1Char('X')));

    // 8. PARAM_VALUE (exact 16-char param_id without trailing null)
    {
        char param_id[16]{};
        std::memcpy(param_id, "BATT_LOW_VOLT_16", 16);
        mavlink_message_t msg{};
        mavlink_msg_param_value_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, param_id, 14.2f, MAV_PARAM_TYPE_REAL32, 400U, 12U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    ASSERT_EQ(param_spy.count(), 1);
    EXPECT_EQ(param_spy.at(0).at(0).toString(), QStringLiteral("BATT_LOW_VOLT_16"));
    EXPECT_FLOAT_EQ(param_spy.at(0).at(1).toFloat(), 14.2f);
    EXPECT_EQ(param_spy.at(0).at(2).toUInt(), static_cast<unsigned>(MAV_PARAM_TYPE_REAL32));
    EXPECT_EQ(param_spy.at(0).at(3).toUInt(), 400U);
    EXPECT_EQ(param_spy.at(0).at(4).toUInt(), 12U);

    // 9. Mission raw forwarding
    {
        mavlink_message_t msg{};
        mavlink_msg_mission_request_int_pack_status(
            1, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, 255U, MAV_COMP_ID_MISSIONPLANNER, 2U, MAV_MISSION_TYPE_MISSION);
        transport.simulateReceive(serializeMavlink(msg));
    }
    ASSERT_EQ(mission_spy.count(), 1);
    const auto forwarded = mission_spy.at(0).at(0).value<mavlink_message_t>();
    EXPECT_EQ(forwarded.msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_INT));
}

TEST(MavlinkSessionTest, FiltersNonVehicleHeartbeatsFromTargetSelectionAndWatchdog) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.setWatchdogTimeoutMs(80);
    session.attachTransport(&transport);

    mavlink_status_t gcs_tx{};
    mavlink_status_t companion_tx{};
    mavlink_status_t generic_tx{};
    mavlink_status_t invalid_ap_tx{};
    mavlink_status_t vehicle_tx{};

    // Non-vehicle heartbeats and broadcast sysid=0 prior to vehicle lock must NEVER lock target or transition to Connected
    transport.simulateReceive(
        makeHeartbeat(0U, MAV_COMP_ID_AUTOPILOT1, invalid_ap_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    transport.simulateReceive(
        makeHeartbeat(255U, MAV_COMP_ID_MISSIONPLANNER, gcs_tx, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID));
    transport.simulateReceive(
        makeHeartbeat(42U, MAV_COMP_ID_ONBOARD_COMPUTER, companion_tx, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID));
    transport.simulateReceive(
        makeHeartbeat(99U, MAV_COMP_ID_AUTOPILOT1, generic_tx, MAV_TYPE_GENERIC, MAV_AUTOPILOT_GENERIC));
    transport.simulateReceive(
        makeHeartbeat(77U, MAV_COMP_ID_AUTOPILOT1, invalid_ap_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_INVALID));

    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.linkState(), LinkState::Connecting);
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);

    // Valid Pixhawk vehicle heartbeat locks target_sysid = 1
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, vehicle_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.targetSystemId(), 1U);
    EXPECT_EQ(session.targetComponentId(), static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
    EXPECT_EQ(session.linkState(), LinkState::Connected);
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);

    // Wait 50 ms (< 80 ms watchdog) -> still Connected
    QTest::qWait(50);
    EXPECT_EQ(session.linkState(), LinkState::Connected);

    // Inject GCS and onboard companion heartbeats with sequence jumps -> must NOT alter target, watchdog, or packet loss!
    gcs_tx.current_tx_seq = 25U;
    companion_tx.current_tx_seq = 12U;
    transport.simulateReceive(
        makeHeartbeat(255U, MAV_COMP_ID_MISSIONPLANNER, gcs_tx, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID));
    transport.simulateReceive(
        makeHeartbeat(42U, MAV_COMP_ID_ONBOARD_COMPUTER, companion_tx, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID));
    companion_tx.current_tx_seq = 40U;
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_GIMBAL, companion_tx, MAV_TYPE_GIMBAL, MAV_AUTOPILOT_INVALID));

    EXPECT_EQ(session.targetSystemId(), 1U);
    EXPECT_EQ(session.targetComponentId(), static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);

    // Wait another 50 ms (total > 80 ms since real vehicle heartbeat) -> LinkLost MUST fire
    QTest::qWait(50);
    EXPECT_EQ(session.linkState(), LinkState::LinkLost);
}

TEST(MavlinkSessionTest, WatchdogTransitionsConnectedToLinkLostAfterTimeout) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.setWatchdogTimeoutMs(80);
    QSignalSpy link_spy(&session, &MavlinkSession::linkStateChanged);
    ASSERT_TRUE(link_spy.isValid());

    session.attachTransport(&transport);
    EXPECT_EQ(session.linkState(), LinkState::Connecting);

    mavlink_status_t tx{};
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.linkState(), LinkState::Connected);

    QTest::qWait(120);
    EXPECT_EQ(session.linkState(), LinkState::LinkLost);

    // Fresh vehicle heartbeat restores Connected
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.linkState(), LinkState::Connected);
    EXPECT_GE(link_spy.count(), 4);
    EXPECT_EQ(link_spy.last().at(0).value<LinkState>(), LinkState::Connected);
}

TEST(MavlinkSessionTest, EncodesModeArmRtlCommandsRetriesAndTracksPacketLoss) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.setAckTimeoutMs(40);
    session.attachTransport(&transport);

    QSignalSpy ack_spy(&session, &MavlinkSession::commandAckReceived);
    ASSERT_TRUE(ack_spy.isValid());

    // First vehicle heartbeat triggers initial stream requests
    mavlink_status_t vehicle_tx{};
    vehicle_tx.current_tx_seq = 0U;
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, vehicle_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));

    const auto init_msgs = transport.decodeSentMessages();
    bool saw_attitude_interval = false;
    bool saw_global_pos_interval = false;
    bool saw_data_stream_all = false;
    for (const auto& m : init_msgs) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_SET_MESSAGE_INTERVAL) {
                const auto requested_id = static_cast<std::uint32_t>(std::lround(cmd.param1));
                if (requested_id == MAVLINK_MSG_ID_ATTITUDE && std::lround(cmd.param2) == 100000L) {
                    saw_attitude_interval = true;
                }
                if (requested_id == MAVLINK_MSG_ID_GLOBAL_POSITION_INT && std::lround(cmd.param2) == 200000L) {
                    saw_global_pos_interval = true;
                }
            }
        } else if (m.msgid == MAVLINK_MSG_ID_REQUEST_DATA_STREAM) {
            mavlink_request_data_stream_t ds{};
            mavlink_msg_request_data_stream_decode(&m, &ds);
            if (ds.req_stream_id == MAV_DATA_STREAM_ALL && ds.req_message_rate == 5U && ds.start_stop == 1U) {
                saw_data_stream_all = true;
            }
        }
    }
    EXPECT_TRUE(saw_attitude_interval);
    EXPECT_TRUE(saw_global_pos_interval);
    EXPECT_TRUE(saw_data_stream_all);

    transport.clearSent();

    // Encode commands: Loiter mode, Arm (force=false), Guided GoTo
    session.requestFlightMode(ArduCopterMode::Loiter);
    session.requestArmDisarm(true, false);
    session.requestSetHomeCurrent();
    session.requestGuidedGoTo(40.905125, 29.277744, 25.0f);

    const auto cmd_msgs = transport.decodeSentMessages();
    bool saw_loiter_cmd = false;
    bool saw_arm_cmd = false;
    bool saw_home_cmd = false;
    bool saw_guided_goto = false;
    for (const auto& m : cmd_msgs) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_DO_SET_MODE &&
                std::lround(cmd.param1) == MAV_MODE_FLAG_CUSTOM_MODE_ENABLED &&
                std::lround(cmd.param2) == static_cast<long>(ArduCopterMode::Loiter)) {
                saw_loiter_cmd = true;
            } else if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM &&
                       std::lround(cmd.param1) == 1L &&
                       std::lround(cmd.param2) == 0L) {
                saw_arm_cmd = true;
            } else if (cmd.command == MAV_CMD_DO_SET_HOME &&
                       std::lround(cmd.param1) == 1L) {
                saw_home_cmd = true;
            }
        } else if (m.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT) {
            mavlink_set_position_target_global_int_t sp{};
            mavlink_msg_set_position_target_global_int_decode(&m, &sp);
            if (sp.coordinate_frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT &&
                sp.type_mask == 0x0FF8U &&
                sp.lat_int == 409051250 &&
                sp.lon_int == 292777440 &&
                std::fabs(sp.alt - 25.0f) < 1e-4f) {
                saw_guided_goto = true;
            }
        }
    }
    EXPECT_TRUE(saw_loiter_cmd);
    EXPECT_TRUE(saw_arm_cmd);
    EXPECT_TRUE(saw_home_cmd);
    EXPECT_TRUE(saw_guided_goto);

    // ACK ARM_DISARM and DO_SET_HOME right away; leave DO_SET_MODE unacked to test retry
    auto send_ack = [&](std::uint16_t cmd_id, std::uint8_t result) {
        mavlink_message_t ack_msg{};
        mavlink_msg_command_ack_pack_status(
            1U,
            MAV_COMP_ID_AUTOPILOT1,
            &vehicle_tx,
            &ack_msg,
            cmd_id,
            result,
            0U,
            0,
            255U,
            MAV_COMP_ID_MISSIONPLANNER);
        transport.simulateReceive(serializeMavlink(ack_msg));
    };

    send_ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    send_ack(MAV_CMD_DO_SET_HOME, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(ack_spy.count(), 2);

    // Wait > 40 ms ack_timeout -> DO_SET_MODE retries once; ARM/HOME must NOT retry
    transport.clearSent();
    QTest::qWait(60);
    const auto retry_msgs = transport.decodeSentMessages();
    int loiter_retries = 0;
    int other_cmd_retries = 0;
    for (const auto& m : retry_msgs) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_DO_SET_MODE) {
                ++loiter_retries;
            } else if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM || cmd.command == MAV_CMD_DO_SET_HOME) {
                ++other_cmd_retries;
            }
        }
    }
    EXPECT_GE(loiter_retries, 1);
    EXPECT_EQ(other_cmd_retries, 0);

    // Feed COMMAND_ACK for DO_SET_MODE -> stops further retries
    send_ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
    transport.clearSent();
    QTest::qWait(60);
    int after_ack_loiter = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_DO_SET_MODE) {
                ++after_ack_loiter;
            }
        }
    }
    EXPECT_EQ(after_ack_loiter, 0);

    // Force-ARM without ACK -> bounded at max 2 retries (3 sends total)
    transport.clearSent();
    session.requestArmDisarm(true, true);
    QTest::qWait(160);
    int force_arm_sends = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_COMPONENT_ARM_DISARM && std::lround(cmd.param2) == 21196L) {
                ++force_arm_sends;
            }
        }
    }
    EXPECT_EQ(force_arm_sends, 3);

    // Sequence gap test: reset seq tracking cleanly on fresh session, send seq=0 then seq=5
    FakeTransport loss_transport(true);
    MavlinkSession loss_session;
    loss_session.attachTransport(&loss_transport);
    mavlink_status_t loss_tx{};
    loss_tx.current_tx_seq = 0U;
    loss_transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, loss_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_DOUBLE_EQ(loss_session.vehicleState().packet_loss_pct, 0.0);

    loss_tx.current_tx_seq = 5U;
    loss_transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, loss_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    // 2 received, 4 dropped (seq 1,2,3,4) -> 100 * 4 / 6 = 66.6667%
    EXPECT_GT(loss_session.vehicleState().packet_loss_pct, 60.0);
    EXPECT_NEAR(loss_session.vehicleState().packet_loss_pct, 100.0 * 4.0 / 6.0, 1e-6);

    // Wrap-around continuity: seq 255 -> 0 adds zero drops
    loss_tx.current_tx_seq = 255U;
    loss_transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, loss_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    const double loss_before_wrap = loss_session.vehicleState().packet_loss_pct;
    loss_tx.current_tx_seq = 0U;
    loss_transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, loss_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_LT(loss_session.vehicleState().packet_loss_pct, loss_before_wrap);
}

TEST(MavlinkSessionTest, SendsGcsHeartbeatAndUpdatesMessageRatesAndResetsOnDetach) {
    FakeTransport transport(false);
    MavlinkSession session;
    session.attachTransport(&transport);
    EXPECT_EQ(session.linkState(), LinkState::Disconnected);

    ASSERT_TRUE(transport.open(TransportConfig{}));
    EXPECT_EQ(session.linkState(), LinkState::Connecting);

    mavlink_status_t tx{};
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.linkState(), LinkState::Connected);

    for (int i = 0; i < 3; ++i) {
        mavlink_message_t att{};
        mavlink_msg_attitude_pack_status(
            1U, MAV_COMP_ID_AUTOPILOT1, &tx, &att, static_cast<std::uint32_t>(i * 100), 0.1f, 0.2f, 0.3f, 0.0f, 0.0f, 0.0f);
        transport.simulateReceive(serializeMavlink(att));
    }

    transport.clearSent();
    QTest::qWait(1080);

    // Verify 1 Hz GCS HEARTBEAT was sent
    bool saw_gcs_hb = false;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            mavlink_heartbeat_t hb{};
            mavlink_msg_heartbeat_decode(&m, &hb);
            if (m.sysid == 255U &&
                m.compid == static_cast<std::uint8_t>(MAV_COMP_ID_MISSIONPLANNER) &&
                hb.type == MAV_TYPE_GCS &&
                hb.autopilot == MAV_AUTOPILOT_INVALID) {
                saw_gcs_hb = true;
            }
        }
    }
    EXPECT_TRUE(saw_gcs_hb);

    // Verify 1-second message rates were populated
    EXPECT_GE(session.vehicleState().msg_rates_hz.value(MAVLINK_MSG_ID_ATTITUDE, 0.0), 2.5);
    EXPECT_GE(session.vehicleState().msg_rates_hz.value(MAVLINK_MSG_ID_HEARTBEAT, 0.0), 0.5);

    // Closing transport resets link state and target tracking cleanly
    transport.close();
    EXPECT_EQ(session.linkState(), LinkState::Disconnected);
    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.targetComponentId(), 0U);

    // Detach resets link state and target tracking cleanly
    session.setWatchdogTimeoutMs(0);
    session.attachTransport(nullptr);
    EXPECT_EQ(session.linkState(), LinkState::Disconnected);
    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.targetComponentId(), 0U);
    mavlink_message_t dummy{};
    EXPECT_FALSE(session.sendMessage(dummy));
}

TEST(MavlinkSessionTest, IgnoresPreLockAndCrossComponentTelemetryAndRejectsSysidZero) {
    FakeTransport transport(true);
    MavlinkSession session;
    QSignalSpy status_spy(&session, &MavlinkSession::statusTextReceived);
    QSignalSpy param_spy(&session, &MavlinkSession::paramValueReceived);
    QSignalSpy sample_spy(&session, &MavlinkSession::telemetrySampleReady);
    ASSERT_TRUE(status_spy.isValid());
    ASSERT_TRUE(param_spy.isValid());
    ASSERT_TRUE(sample_spy.isValid());

    session.attachTransport(&transport);
    EXPECT_EQ(session.linkState(), LinkState::Connecting);

    // Pre-lock telemetry from companion (sysid=42) must be completely ignored
    mavlink_status_t companion_tx{};
    companion_tx.current_tx_seq = 0U;
    {
        mavlink_message_t msg{};
        mavlink_msg_attitude_pack_status(
            42U, MAV_COMP_ID_ONBOARD_COMPUTER, &companion_tx, &msg, 100U, 0.9f, -0.5f, 1.2f, 0.0f, 0.0f, 0.0f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    companion_tx.current_tx_seq = 5U;
    {
        mavlink_message_t msg{};
        mavlink_msg_sys_status_pack_status(
            42U,
            MAV_COMP_ID_ONBOARD_COMPUTER,
            &companion_tx,
            &msg,
            0U,
            0U,
            0U,
            0U,
            12345U,
            500,
            55,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        mavlink_message_t msg{};
        mavlink_msg_global_position_int_pack_status(
            42U, MAV_COMP_ID_ONBOARD_COMPUTER, &companion_tx, &msg, 100U, 100000000, 200000000, 50000, 10000, 0, 0, -100, 9000U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        char text_buf[50]{};
        constexpr char kCompanionMsg[] = "Companion pre-lock";
        std::memcpy(text_buf, kCompanionMsg, sizeof(kCompanionMsg));
        mavlink_message_t msg{};
        mavlink_msg_statustext_pack_status(
            42U, MAV_COMP_ID_ONBOARD_COMPUTER, &companion_tx, &msg, MAV_SEVERITY_INFO, text_buf, 0U, 0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        char param_id[16]{};
        std::memcpy(param_id, "TEST_PARAM_01", 13);
        mavlink_message_t msg{};
        mavlink_msg_param_value_pack_status(
            42U, MAV_COMP_ID_ONBOARD_COMPUTER, &companion_tx, &msg, param_id, 1.0f, MAV_PARAM_TYPE_REAL32, 1U, 0U);
        transport.simulateReceive(serializeMavlink(msg));
    }

    EXPECT_DOUBLE_EQ(session.vehicleState().roll_deg, 0.0);
    EXPECT_DOUBLE_EQ(session.vehicleState().battery_v, 0.0);
    EXPECT_EQ(session.vehicleState().battery_pct, -1);
    EXPECT_DOUBLE_EQ(session.vehicleState().position.lat_deg, 40.905125);
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);
    EXPECT_EQ(status_spy.count(), 0);
    EXPECT_EQ(param_spy.count(), 0);
    EXPECT_EQ(sample_spy.count(), 0);

    // Broadcast sysid=0 vehicle heartbeat must be rejected
    mavlink_status_t zero_tx{};
    transport.simulateReceive(
        makeHeartbeat(0U, MAV_COMP_ID_AUTOPILOT1, zero_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.linkState(), LinkState::Connecting);

    // Lock real autopilot (1, MAV_COMP_ID_AUTOPILOT1)
    mavlink_status_t ap_tx{};
    ap_tx.current_tx_seq = 0U;
    transport.simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, ap_tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.targetSystemId(), 1U);
    EXPECT_EQ(session.linkState(), LinkState::Connected);
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);

    // Post-lock telemetry from same sysid=1 but different compid (MAV_COMP_ID_GIMBAL) must be ignored
    mavlink_status_t gimbal_tx{};
    gimbal_tx.current_tx_seq = 0U;
    {
        mavlink_message_t msg{};
        mavlink_msg_sys_status_pack_status(
            1U,
            MAV_COMP_ID_GIMBAL,
            &gimbal_tx,
            &msg,
            0U,
            0U,
            0U,
            0U,
            9999U,
            300,
            42,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    gimbal_tx.current_tx_seq = 5U;
    {
        mavlink_message_t msg{};
        mavlink_msg_attitude_pack_status(
            1U, MAV_COMP_ID_GIMBAL, &gimbal_tx, &msg, 200U, 1.2f, 0.8f, 2.0f, 0.0f, 0.0f, 0.0f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        mavlink_message_t msg{};
        mavlink_msg_global_position_int_pack_status(
            1U, MAV_COMP_ID_GIMBAL, &gimbal_tx, &msg, 210U, 111111111, 222222222, 90000, 30000, 0, 0, -300, 4500U);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        mavlink_message_t msg{};
        mavlink_msg_vfr_hud_pack_status(
            1U, MAV_COMP_ID_GIMBAL, &gimbal_tx, &msg, 22.0f, 25.0f, 90, 80, 99.0f, 4.0f);
        transport.simulateReceive(serializeMavlink(msg));
    }
    {
        mavlink_message_t msg{};
        mavlink_msg_gps_raw_int_pack_status(
            1U,
            MAV_COMP_ID_GIMBAL,
            &gimbal_tx,
            &msg,
            4000ULL,
            GPS_FIX_TYPE_RTK_FIXED,
            111111111,
            222222222,
            90000,
            50U,
            50U,
            100U,
            100U,
            20U,
            90000,
            100U,
            100U,
            100U,
            100U,
            0U);
        transport.simulateReceive(serializeMavlink(msg));
    }

    EXPECT_DOUBLE_EQ(session.vehicleState().battery_v, 0.0);
    EXPECT_EQ(session.vehicleState().battery_pct, -1);
    EXPECT_DOUBLE_EQ(session.vehicleState().roll_deg, 0.0);
    EXPECT_DOUBLE_EQ(session.vehicleState().pitch_deg, 0.0);
    EXPECT_DOUBLE_EQ(session.vehicleState().yaw_deg, 0.0);
    EXPECT_DOUBLE_EQ(session.vehicleState().position.lat_deg, 40.905125);
    EXPECT_DOUBLE_EQ(session.vehicleState().groundspeed_mps, 0.0);
    EXPECT_EQ(session.vehicleState().gps_fix, GpsFixType::NoGps);
    EXPECT_EQ(session.vehicleState().satellites_visible, 0U);
    EXPECT_DOUBLE_EQ(session.vehicleState().packet_loss_pct, 0.0);
    EXPECT_EQ(sample_spy.count(), 0);
}

TEST(MavlinkSessionTest, CommandAckInProgressRestartsTimerAndExternalTransportDestroyResetsSession) {
    auto* dynamic_transport = new FakeTransport(true);
    MavlinkSession session;
    session.setAckTimeoutMs(50);
    session.attachTransport(dynamic_transport);

    QSignalSpy ack_spy(&session, &MavlinkSession::commandAckReceived);
    QSignalSpy link_spy(&session, &MavlinkSession::linkStateChanged);
    ASSERT_TRUE(ack_spy.isValid());
    ASSERT_TRUE(link_spy.isValid());

    mavlink_status_t tx{};
    dynamic_transport->simulateReceive(
        makeHeartbeat(1U, MAV_COMP_ID_AUTOPILOT1, tx, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA));
    EXPECT_EQ(session.linkState(), LinkState::Connected);
    dynamic_transport->clearSent();

    session.requestSetHomeCurrent();
    QTest::qWait(30);

    // Feed MAV_RESULT_IN_PROGRESS -> keeps command queued and restarts 50 ms ack timer
    auto send_ack = [&](std::uint8_t result) {
        mavlink_message_t ack_msg{};
        mavlink_msg_command_ack_pack_status(
            1U,
            MAV_COMP_ID_AUTOPILOT1,
            &tx,
            &ack_msg,
            MAV_CMD_DO_SET_HOME,
            result,
            50U,
            0,
            255U,
            MAV_COMP_ID_MISSIONPLANNER);
        dynamic_transport->simulateReceive(serializeMavlink(ack_msg));
    };

    dynamic_transport->clearSent();
    send_ack(MAV_RESULT_IN_PROGRESS);
    EXPECT_EQ(ack_spy.count(), 1);
    EXPECT_EQ(ack_spy.at(0).at(1).toUInt(), static_cast<unsigned>(MAV_RESULT_IN_PROGRESS));

    // At 30 ms after IN_PROGRESS (60 ms after initial send > 50 ms), timer was restarted so NO retry yet
    QTest::qWait(30);
    EXPECT_TRUE(dynamic_transport->decodeSentMessages().empty());

    // After another 40 ms (total 70 ms > 50 ms since IN_PROGRESS), command is still queued and retries once
    QTest::qWait(40);
    int retries = 0;
    for (const auto& m : dynamic_transport->decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t cmd{};
            mavlink_msg_command_long_decode(&m, &cmd);
            if (cmd.command == MAV_CMD_DO_SET_HOME) {
                ++retries;
            }
        }
    }
    EXPECT_GE(retries, 1);

    send_ack(MAV_RESULT_ACCEPTED);

    // Destroying transport externally must cleanly reset session via QObject::destroyed
    link_spy.clear();
    delete dynamic_transport;
    dynamic_transport = nullptr;

    EXPECT_EQ(session.linkState(), LinkState::Disconnected);
    EXPECT_EQ(session.targetSystemId(), 0U);
    EXPECT_EQ(session.targetComponentId(), 0U);
    ASSERT_GE(link_spy.count(), 1);
    EXPECT_EQ(link_spy.last().at(0).value<LinkState>(), LinkState::Disconnected);
    mavlink_message_t dummy{};
    EXPECT_FALSE(session.sendMessage(dummy));
}

} // namespace
