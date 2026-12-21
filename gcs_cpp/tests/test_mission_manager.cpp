#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <vector>

#include <QByteArray>
#include <QElapsedTimer>
#include <QList>
#include <QSignalSpy>
#include <QString>
#include <QStringList>
#include <QTest>

#include <gtest/gtest.h>

#include "core/comms/transport.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/mission_manager.hpp"
#include "core/mavlink/parameter_manager.hpp"

namespace {

using sar::gcs::GeofenceConfig;
using sar::gcs::IMavlinkTransport;
using sar::gcs::MavlinkSession;
using sar::gcs::MissionItem;
using sar::gcs::MissionManager;
using sar::gcs::ParamEntry;
using sar::gcs::ParameterManager;
using sar::gcs::TransportConfig;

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
        sent_stream_.clear();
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
    QByteArray sent_stream_;
};

QByteArray serializeMavlink(const mavlink_message_t& msg) {
    std::uint8_t buf[MAVLINK_MAX_PACKET_LEN]{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return QByteArray(reinterpret_cast<const char*>(buf), static_cast<qsizetype>(len));
}

QByteArray makeVehicleHeartbeat(mavlink_status_t& tx, std::uint32_t sysid = 1U) {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        MAV_TYPE_QUADROTOR,
        MAV_AUTOPILOT_ARDUPILOTMEGA,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        0U,
        MAV_STATE_ACTIVE);
    return serializeMavlink(msg);
}

QByteArray makeMissionRequestInt(mavlink_status_t& tx,
                                 std::uint16_t seq,
                                 std::uint32_t sysid = 1U,
                                 std::uint32_t target_sys = MavlinkSession::kGcsSystemId,
                                 std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
    mavlink_message_t msg{};
    mavlink_msg_mission_request_int_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        target_sys,
        MavlinkSession::kGcsComponentId,
        seq,
        mission_type);
    return serializeMavlink(msg);
}

QByteArray makeLegacyMissionRequest(mavlink_status_t& tx,
                                    std::uint16_t seq,
                                    std::uint32_t sysid = 1U,
                                    std::uint32_t target_sys = MavlinkSession::kGcsSystemId,
                                    std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
    mavlink_message_t msg{};
    mavlink_msg_mission_request_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        target_sys,
        MavlinkSession::kGcsComponentId,
        seq,
        mission_type);
    return serializeMavlink(msg);
}

QByteArray makeMissionAck(mavlink_status_t& tx,
                          std::uint8_t type,
                          std::uint32_t sysid = 1U,
                          std::uint32_t target_sys = MavlinkSession::kGcsSystemId,
                          std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
    mavlink_message_t msg{};
    mavlink_msg_mission_ack_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        target_sys,
        MavlinkSession::kGcsComponentId,
        type,
        mission_type,
        0U);
    return serializeMavlink(msg);
}

QByteArray makeMissionCount(mavlink_status_t& tx,
                            std::uint16_t count,
                            std::uint32_t sysid = 1U,
                            std::uint32_t target_sys = MavlinkSession::kGcsSystemId,
                            std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
    mavlink_message_t msg{};
    mavlink_msg_mission_count_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        target_sys,
        MavlinkSession::kGcsComponentId,
        count,
        mission_type,
        0U);
    return serializeMavlink(msg);
}

QByteArray makeMissionItemInt(mavlink_status_t& tx,
                              const MissionItem& item,
                              std::uint16_t seq,
                              std::uint32_t sysid = 1U,
                              std::uint32_t target_sys = MavlinkSession::kGcsSystemId,
                              std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
    mavlink_message_t msg{};
    mavlink_msg_mission_item_int_pack_status(
        sysid,
        MAV_COMP_ID_AUTOPILOT1,
        &tx,
        &msg,
        target_sys,
        MavlinkSession::kGcsComponentId,
        seq,
        item.frame,
        item.command,
        item.current ? 1U : 0U,
        item.autocontinue ? 1U : 0U,
        item.param1,
        item.param2,
        item.param3,
        item.param4,
        static_cast<std::int32_t>(std::llround(item.lat * 1e7)),
        static_cast<std::int32_t>(std::llround(item.lon * 1e7)),
        item.alt_m,
        mission_type);
    return serializeMavlink(msg);
}

template <typename Predicate>
bool waitUntil(Predicate&& pred, int timeout_ms = 1000) {
    QElapsedTimer timer;
    timer.start();
    while (!pred()) {
        if (timer.elapsed() >= timeout_ms) {
            return false;
        }
        QTest::qWait(10);
    }
    return true;
}

TEST(MissionManagerTest, UploadsThreeWaypointsAndDownloadsRoundTrip) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    MissionManager mgr(&session);
    EXPECT_EQ(mgr.stepTimeoutMs(), 1500);
    mgr.setStepTimeoutMs(2);
    EXPECT_EQ(mgr.stepTimeoutMs(), 10);
    mgr.setStepTimeoutMs(100);

    QSignalSpy uploaded_spy(&mgr, &MissionManager::missionUploaded);
    QSignalSpy downloaded_spy(&mgr, &MissionManager::missionDownloaded);
    QSignalSpy cleared_spy(&mgr, &MissionManager::missionCleared);
    QSignalSpy failed_spy(&mgr, &MissionManager::missionFailed);
    QSignalSpy progress_spy(&mgr, &MissionManager::progressChanged);
    ASSERT_TRUE(uploaded_spy.isValid());
    ASSERT_TRUE(downloaded_spy.isValid());
    ASSERT_TRUE(cleared_spy.isValid());
    ASSERT_TRUE(failed_spy.isValid());
    ASSERT_TRUE(progress_spy.isValid());

    // Invalid coordinate checks before valid upload
    MissionItem bad_lat;
    bad_lat.lat = 95.0;
    bad_lat.lon = 29.277744;
    mgr.uploadMission({bad_lat});
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_FALSE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);
    EXPECT_TRUE(transport.decodeSentMessages().empty());
    uploaded_spy.clear();
    failed_spy.clear();

    MissionItem bad_alt;
    bad_alt.lat = 40.905125;
    bad_alt.lon = 29.277744;
    bad_alt.alt_m = std::numeric_limits<float>::quiet_NaN();
    mgr.uploadMission({bad_alt});
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_FALSE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);
    uploaded_spy.clear();
    failed_spy.clear();

    // 3 waypoints at default home (non-normalized seq inputs)
    MissionItem wp0;
    wp0.seq = 99U;
    wp0.command = MAV_CMD_NAV_WAYPOINT;
    wp0.lat = 40.905125;
    wp0.lon = 29.277744;
    wp0.alt_m = 30.0f;
    wp0.param1 = 1.0f;
    wp0.param2 = 2.5f;
    wp0.current = true;
    wp0.autocontinue = true;

    MissionItem wp1;
    wp1.seq = 88U;
    wp1.command = MAV_CMD_NAV_LOITER_UNLIM;
    wp1.lat = 40.906125;
    wp1.lon = 29.278744;
    wp1.alt_m = 45.5f;
    wp1.param3 = 25.0f;
    wp1.current = false;
    wp1.autocontinue = true;

    MissionItem wp2;
    wp2.seq = 77U;
    wp2.command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    wp2.lat = 0.0;
    wp2.lon = 0.0;
    wp2.alt_m = 0.0f;
    wp2.current = false;
    wp2.autocontinue = true;

    const QList<MissionItem> plan{wp0, wp1, wp2};
    mgr.uploadMission(plan);

    // Concurrent operation must be rejected while upload is active
    mgr.downloadMission();
    EXPECT_EQ(failed_spy.count(), 1);
    failed_spy.clear();

    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        ASSERT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_COUNT));
        mavlink_mission_count_t mc{};
        mavlink_msg_mission_count_decode(&sent[0], &mc);
        EXPECT_EQ(mc.count, 3U);
        EXPECT_EQ(mc.mission_type, static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION));
    }

    // Wrong sysid and wrong mission_type must be ignored
    mavlink_status_t foreign_tx{};
    transport.simulateReceive(makeMissionRequestInt(foreign_tx, 0U, 99U));
    transport.simulateReceive(
        makeMissionRequestInt(vehicle_tx, 0U, 1U, MavlinkSession::kGcsSystemId, MAV_MISSION_TYPE_FENCE));
    EXPECT_EQ(transport.decodeSentMessages().size(), 1U);

    // Upload handshake: MISSION_REQUEST_INT(0), legacy MISSION_REQUEST(1), MISSION_REQUEST_INT(2)
    transport.clearSent();
    transport.simulateReceive(makeMissionRequestInt(vehicle_tx, 0U));
    transport.simulateReceive(makeLegacyMissionRequest(vehicle_tx, 1U));
    transport.simulateReceive(makeMissionRequestInt(vehicle_tx, 2U));

    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 3U);
        for (int i = 0; i < 3; ++i) {
            ASSERT_EQ(sent[static_cast<std::size_t>(i)].msgid,
                      static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ITEM_INT));
            mavlink_mission_item_int_t mi{};
            mavlink_msg_mission_item_int_decode(&sent[static_cast<std::size_t>(i)], &mi);
            EXPECT_EQ(mi.seq, static_cast<std::uint16_t>(i));
            EXPECT_EQ(mi.frame, static_cast<std::uint8_t>(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT));
            EXPECT_EQ(mi.command, plan[i].command);
            EXPECT_EQ(mi.x, static_cast<std::int32_t>(std::llround(plan[i].lat * 1e7)));
            EXPECT_EQ(mi.y, static_cast<std::int32_t>(std::llround(plan[i].lon * 1e7)));
            EXPECT_FLOAT_EQ(mi.z, plan[i].alt_m);
            EXPECT_EQ(mi.mission_type, static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION));
        }
    }

    ASSERT_EQ(progress_spy.count(), 3);
    EXPECT_EQ(progress_spy.at(0).at(0).toInt(), 1);
    EXPECT_EQ(progress_spy.at(1).at(0).toInt(), 2);
    EXPECT_EQ(progress_spy.at(2).at(0).toInt(), 3);
    EXPECT_EQ(progress_spy.at(2).at(1).toInt(), 3);

    transport.simulateReceive(makeMissionAck(vehicle_tx, MAV_MISSION_ACCEPTED));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_TRUE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 0);
    ASSERT_EQ(mgr.items().size(), 3);
    EXPECT_EQ(mgr.items()[0].seq, 0U);
    EXPECT_EQ(mgr.items()[1].seq, 1U);
    EXPECT_EQ(mgr.items()[2].seq, 2U);

    // Download round-trip
    transport.clearSent();
    progress_spy.clear();
    mgr.downloadMission();

    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        ASSERT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_LIST));
        mavlink_mission_request_list_t rl{};
        mavlink_msg_mission_request_list_decode(&sent[0], &rl);
        EXPECT_EQ(rl.mission_type, static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION));
    }

    transport.clearSent();
    transport.simulateReceive(makeMissionCount(vehicle_tx, 3U));
    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        ASSERT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_INT));
        mavlink_mission_request_int_t rq{};
        mavlink_msg_mission_request_int_decode(&sent[0], &rq);
        EXPECT_EQ(rq.seq, 0U);
    }

    // Out-of-order item seq=2 must be ignored while expecting seq=0
    transport.clearSent();
    transport.simulateReceive(makeMissionItemInt(vehicle_tx, wp2, 2U));
    EXPECT_TRUE(transport.decodeSentMessages().empty());

    // Now feed 0, 1, 2 in order
    transport.simulateReceive(makeMissionItemInt(vehicle_tx, wp0, 0U));
    transport.simulateReceive(makeMissionItemInt(vehicle_tx, wp1, 1U));
    transport.simulateReceive(makeMissionItemInt(vehicle_tx, wp2, 2U));

    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 3U);
        EXPECT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_INT));
        EXPECT_EQ(sent[1].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_INT));
        EXPECT_EQ(sent[2].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));

        mavlink_mission_request_int_t rq1{};
        mavlink_msg_mission_request_int_decode(&sent[0], &rq1);
        EXPECT_EQ(rq1.seq, 1U);

        mavlink_mission_request_int_t rq2{};
        mavlink_msg_mission_request_int_decode(&sent[1], &rq2);
        EXPECT_EQ(rq2.seq, 2U);

        mavlink_mission_ack_t ack{};
        mavlink_msg_mission_ack_decode(&sent[2], &ack);
        EXPECT_EQ(ack.type, static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED));
        EXPECT_EQ(ack.mission_type, static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION));
    }

    ASSERT_EQ(downloaded_spy.count(), 1);
    const auto downloaded = downloaded_spy.at(0).at(0).value<QList<MissionItem>>();
    ASSERT_EQ(downloaded.size(), 3);
    EXPECT_NEAR(downloaded[0].lat, 40.905125, 1e-7);
    EXPECT_NEAR(downloaded[0].lon, 29.277744, 1e-7);
    EXPECT_FLOAT_EQ(downloaded[0].alt_m, 30.0f);
    EXPECT_TRUE(downloaded[0].current);
    EXPECT_EQ(downloaded[1].command, static_cast<quint16>(MAV_CMD_NAV_LOITER_UNLIM));
    EXPECT_FLOAT_EQ(downloaded[1].param3, 25.0f);
    EXPECT_EQ(downloaded[2].command, static_cast<quint16>(MAV_CMD_NAV_RETURN_TO_LAUNCH));

    // Clear mission
    transport.clearSent();
    mgr.clearMission();
    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        EXPECT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_CLEAR_ALL));
    }
    transport.simulateReceive(makeMissionAck(vehicle_tx, MAV_MISSION_ACCEPTED));
    ASSERT_EQ(cleared_spy.count(), 1);
    EXPECT_TRUE(cleared_spy.at(0).at(0).toBool());
    EXPECT_TRUE(mgr.items().isEmpty());
}

TEST(MissionManagerTest, HandlesEmptyMissionDownloadAndGeofenceMapping) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    MissionManager mgr(&session);
    QSignalSpy uploaded_spy(&mgr, &MissionManager::missionUploaded);
    QSignalSpy downloaded_spy(&mgr, &MissionManager::missionDownloaded);
    ASSERT_TRUE(uploaded_spy.isValid());
    ASSERT_TRUE(downloaded_spy.isValid());

    // Empty upload
    mgr.uploadMission({});
    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        mavlink_mission_count_t mc{};
        mavlink_msg_mission_count_decode(&sent[0], &mc);
        EXPECT_EQ(mc.count, 0U);
    }
    transport.simulateReceive(makeMissionAck(vehicle_tx, MAV_MISSION_ACCEPTED));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_TRUE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_TRUE(mgr.items().isEmpty());

    // Empty download: MISSION_COUNT == 0 sends MISSION_ACK(MAV_MISSION_ACCEPTED)
    transport.clearSent();
    mgr.downloadMission();
    transport.clearSent();
    transport.simulateReceive(makeMissionCount(vehicle_tx, 0U));

    {
        const auto sent = transport.decodeSentMessages();
        ASSERT_EQ(sent.size(), 1U);
        ASSERT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));
        mavlink_mission_ack_t ack{};
        mavlink_msg_mission_ack_decode(&sent[0], &ack);
        EXPECT_EQ(ack.type, static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED));
        EXPECT_EQ(ack.mission_type, static_cast<std::uint8_t>(MAV_MISSION_TYPE_MISSION));
    }
    ASSERT_EQ(downloaded_spy.count(), 1);
    EXPECT_TRUE(downloaded_spy.at(0).at(0).value<QList<MissionItem>>().isEmpty());

    // Geofence mapping from parameters
    const QList<ParamEntry> params{
        {QStringLiteral("FENCE_ENABLE"), 1.0f, MAV_PARAM_TYPE_INT8, 0U},
        {QStringLiteral("FENCE_ALT_MAX"), 150.0f, MAV_PARAM_TYPE_REAL32, 1U},
        {QStringLiteral("FENCE_RADIUS"), 400.0f, MAV_PARAM_TYPE_REAL32, 2U},
        {QStringLiteral("FENCE_TYPE"), 3.0f, MAV_PARAM_TYPE_INT8, 3U},
        {QStringLiteral("FENCE_ACTION"), 1.0f, MAV_PARAM_TYPE_INT8, 4U},
    };
    const GeofenceConfig parsed_fence = MissionManager::geofenceFromParameters(params);
    EXPECT_TRUE(parsed_fence.enabled);
    EXPECT_DOUBLE_EQ(parsed_fence.max_alt_m, 150.0);
    EXPECT_DOUBLE_EQ(parsed_fence.max_radius_m, 400.0);
    EXPECT_EQ(parsed_fence.type, 3);
    EXPECT_EQ(parsed_fence.action, 1);

    // Apply geofence to ParameterManager and verify sequential queued writes
    ParameterManager param_mgr(&session);
    param_mgr.setRetryIntervalMs(40);
    QSignalSpy param_updated_spy(&param_mgr, &ParameterManager::parameterUpdated);
    ASSERT_TRUE(param_updated_spy.isValid());

    transport.clearSent();
    GeofenceConfig next_fence;
    next_fence.enabled = true;
    next_fence.max_alt_m = 120.0;
    next_fence.max_radius_m = 250.0;
    next_fence.type = 3;
    next_fence.action = 1;
    MissionManager::applyGeofenceToParameters(param_mgr, next_fence);

    // Echo back all 5 PARAM_SET commands sequentially and verify enable order (limits before FENCE_ENABLE)
    QStringList enable_order;
    for (int i = 0; i < 5; ++i) {
        const auto msgs = transport.decodeSentMessages();
        ASSERT_EQ(msgs.size(), static_cast<std::size_t>(i + 1));
        ASSERT_EQ(msgs[static_cast<std::size_t>(i)].msgid,
                  static_cast<std::uint32_t>(MAVLINK_MSG_ID_PARAM_SET));
        mavlink_param_set_t ps{};
        mavlink_msg_param_set_decode(&msgs[static_cast<std::size_t>(i)], &ps);

        const auto end_it = std::find(std::begin(ps.param_id), std::end(ps.param_id), '\0');
        const QString param_name = QString::fromLatin1(
            ps.param_id,
            static_cast<qsizetype>(std::distance(std::begin(ps.param_id), end_it)));
        enable_order.append(param_name);

        mavlink_message_t echo{};
        mavlink_msg_param_value_pack_status(
            1U,
            MAV_COMP_ID_AUTOPILOT1,
            &vehicle_tx,
            &echo,
            ps.param_id,
            ps.param_value,
            ps.param_type,
            5U,
            static_cast<std::uint16_t>(i));
        transport.simulateReceive(serializeMavlink(echo));
    }
    EXPECT_EQ(param_updated_spy.count(), 5);
    EXPECT_EQ(enable_order,
              (QStringList{
                  QStringLiteral("FENCE_TYPE"),
                  QStringLiteral("FENCE_ACTION"),
                  QStringLiteral("FENCE_ALT_MAX"),
                  QStringLiteral("FENCE_RADIUS"),
                  QStringLiteral("FENCE_ENABLE"),
              }));

    // Disabling geofence must send FENCE_ENABLE (0.0) first before updating limit fields
    transport.clearSent();
    param_updated_spy.clear();
    GeofenceConfig disable_fence = next_fence;
    disable_fence.enabled = false;
    MissionManager::applyGeofenceToParameters(param_mgr, disable_fence);

    QStringList disable_order;
    for (int i = 0; i < 5; ++i) {
        const auto msgs = transport.decodeSentMessages();
        ASSERT_EQ(msgs.size(), static_cast<std::size_t>(i + 1));
        ASSERT_EQ(msgs[static_cast<std::size_t>(i)].msgid,
                  static_cast<std::uint32_t>(MAVLINK_MSG_ID_PARAM_SET));
        mavlink_param_set_t ps{};
        mavlink_msg_param_set_decode(&msgs[static_cast<std::size_t>(i)], &ps);

        const auto end_it = std::find(std::begin(ps.param_id), std::end(ps.param_id), '\0');
        const QString param_name = QString::fromLatin1(
            ps.param_id,
            static_cast<qsizetype>(std::distance(std::begin(ps.param_id), end_it)));
        disable_order.append(param_name);
        if (param_name == QLatin1String("FENCE_ENABLE")) {
            EXPECT_FLOAT_EQ(ps.param_value, 0.0f);
        }

        mavlink_message_t echo{};
        mavlink_msg_param_value_pack_status(
            1U,
            MAV_COMP_ID_AUTOPILOT1,
            &vehicle_tx,
            &echo,
            ps.param_id,
            ps.param_value,
            ps.param_type,
            5U,
            static_cast<std::uint16_t>(i));
        transport.simulateReceive(serializeMavlink(echo));
    }
    EXPECT_EQ(param_updated_spy.count(), 5);
    EXPECT_EQ(disable_order,
              (QStringList{
                  QStringLiteral("FENCE_ENABLE"),
                  QStringLiteral("FENCE_TYPE"),
                  QStringLiteral("FENCE_ACTION"),
                  QStringLiteral("FENCE_ALT_MAX"),
                  QStringLiteral("FENCE_RADIUS"),
              }));
}

TEST(MissionManagerTest, RetriesDroppedMissionStepAndReportsTimeout) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    MissionManager mgr(&session);
    mgr.setStepTimeoutMs(35);

    QSignalSpy uploaded_spy(&mgr, &MissionManager::missionUploaded);
    QSignalSpy cleared_spy(&mgr, &MissionManager::missionCleared);
    QSignalSpy failed_spy(&mgr, &MissionManager::missionFailed);
    ASSERT_TRUE(uploaded_spy.isValid());
    ASSERT_TRUE(cleared_spy.isValid());
    ASSERT_TRUE(failed_spy.isValid());

    MissionItem wp;
    wp.lat = 40.905125;
    wp.lon = 29.277744;
    wp.alt_m = 25.0f;

    // 1. Dropped MISSION_REQUEST_INT (no response to MISSION_COUNT) -> 1 initial + 3 retries = 4 MISSION_COUNT
    mgr.uploadMission({wp});
    ASSERT_TRUE(waitUntil([&uploaded_spy]() { return uploaded_spy.count() >= 1; }, 1000));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_FALSE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);

    int count_packets = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_MISSION_COUNT) {
            ++count_packets;
        }
    }
    EXPECT_EQ(count_packets, 4);

    // 2. Dropped MISSION_ACK after MISSION_ITEM_INT(0) -> retries MISSION_ITEM_INT <= 3 times
    uploaded_spy.clear();
    failed_spy.clear();
    transport.clearSent();

    mgr.uploadMission({wp});
    transport.simulateReceive(makeMissionRequestInt(vehicle_tx, 0U));
    ASSERT_TRUE(waitUntil([&uploaded_spy]() { return uploaded_spy.count() >= 1; }, 1000));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_FALSE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);

    int item_packets = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_MISSION_ITEM_INT) {
            ++item_packets;
        }
    }
    EXPECT_EQ(item_packets, 4);

    // 3. Dropped MISSION_ITEM_INT(0) during download -> retries MISSION_REQUEST_INT(0) <= 3 times
    failed_spy.clear();
    transport.clearSent();

    mgr.downloadMission();
    transport.simulateReceive(makeMissionCount(vehicle_tx, 1U));
    ASSERT_TRUE(waitUntil([&failed_spy]() { return failed_spy.count() >= 1; }, 1000));
    EXPECT_EQ(failed_spy.count(), 1);

    int req_int_packets = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
            ++req_int_packets;
        }
    }
    EXPECT_EQ(req_int_packets, 4);

    // 4. Dropped MISSION_ACK on clearMission -> retries MISSION_CLEAR_ALL <= 3 times
    cleared_spy.clear();
    failed_spy.clear();
    transport.clearSent();

    mgr.clearMission();
    ASSERT_TRUE(waitUntil([&cleared_spy]() { return cleared_spy.count() >= 1; }, 1000));
    ASSERT_EQ(cleared_spy.count(), 1);
    EXPECT_FALSE(cleared_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);

    int clear_packets = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_MISSION_CLEAR_ALL) {
            ++clear_packets;
        }
    }
    EXPECT_EQ(clear_packets, 4);

    // 5. Vehicle rejects upload immediately with MISSION_ACK(MAV_MISSION_DENIED) and returns to Idle
    uploaded_spy.clear();
    failed_spy.clear();
    mgr.uploadMission({wp});
    transport.simulateReceive(makeMissionAck(vehicle_tx, MAV_MISSION_DENIED));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_FALSE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 1);

    // Confirm manager recovered to Idle and accepts a new operation
    uploaded_spy.clear();
    failed_spy.clear();
    mgr.uploadMission({wp});
    transport.simulateReceive(makeMissionRequestInt(vehicle_tx, 0U));
    transport.simulateReceive(makeMissionAck(vehicle_tx, MAV_MISSION_ACCEPTED));
    ASSERT_EQ(uploaded_spy.count(), 1);
    EXPECT_TRUE(uploaded_spy.at(0).at(0).toBool());
    EXPECT_EQ(failed_spy.count(), 0);
}

} // namespace
