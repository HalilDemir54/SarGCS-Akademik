#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <QByteArray>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QList>
#include <QSignalSpy>
#include <QString>
#include <QTemporaryDir>
#include <QTest>

#include <gtest/gtest.h>

#include "core/comms/transport.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/parameter_manager.hpp"

namespace {

using sar::gcs::IMavlinkTransport;
using sar::gcs::MavlinkSession;
using sar::gcs::ParamDiff;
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

QByteArray makeParamValue(mavlink_status_t& tx,
                          const QByteArray& name_bytes,
                          float value,
                          std::uint8_t type,
                          std::uint16_t count,
                          std::uint16_t index,
                          std::uint32_t sysid = 1U) {
    char param_id[16]{};
    const auto copy_len = std::min<std::size_t>(static_cast<std::size_t>(name_bytes.size()), sizeof(param_id));
    if (copy_len > 0U) {
        std::memcpy(param_id, name_bytes.constData(), copy_len);
    }
    mavlink_message_t msg{};
    mavlink_msg_param_value_pack_status(
        sysid, MAV_COMP_ID_AUTOPILOT1, &tx, &msg, param_id, value, type, count, index);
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

TEST(ParameterManagerTest, DownloadsFullParameterListAndTracksProgress) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    ParameterManager mgr(&session);
    EXPECT_EQ(mgr.retryIntervalMs(), 800);
    mgr.setRetryIntervalMs(2);
    EXPECT_EQ(mgr.retryIntervalMs(), 10);
    mgr.setRetryIntervalMs(50);
    EXPECT_EQ(mgr.retryIntervalMs(), 50);

    QSignalSpy progress_spy(&mgr, &ParameterManager::progressChanged);
    QSignalSpy synced_spy(&mgr, &ParameterManager::parametersSynced);
    QSignalSpy timeout_spy(&mgr, &ParameterManager::parameterSyncTimedOut);
    ASSERT_TRUE(progress_spy.isValid());
    ASSERT_TRUE(synced_spy.isValid());
    ASSERT_TRUE(timeout_spy.isValid());

    mgr.requestAllParameters();
    EXPECT_TRUE(mgr.isSyncing());

    const auto sent = transport.decodeSentMessages();
    int list_reqs = 0;
    for (const auto& m : sent) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
            mavlink_param_request_list_t req{};
            mavlink_msg_param_request_list_decode(&m, &req);
            EXPECT_EQ(req.target_system, 1U);
            EXPECT_EQ(req.target_component, static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
            ++list_reqs;
        }
    }
    EXPECT_EQ(list_reqs, 1);

    transport.simulateReceive(
        makeParamValue(vehicle_tx, "ARMING_CHECK", 1.0f, MAV_PARAM_TYPE_INT8, 3U, 0U));
    // Duplicate index 0 must not double-count progress
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "ARMING_CHECK", 1.0f, MAV_PARAM_TYPE_INT8, 3U, 0U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "BATT_MONITOR", 4.0f, MAV_PARAM_TYPE_INT8, 3U, 1U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "SIXTEEN_CHAR_PRM", 500.5f, MAV_PARAM_TYPE_REAL32, 3U, 2U));

    EXPECT_FALSE(mgr.isSyncing());
    EXPECT_EQ(timeout_spy.count(), 0);
    ASSERT_EQ(progress_spy.count(), 3);
    EXPECT_EQ(progress_spy.at(0).at(0).toInt(), 1);
    EXPECT_EQ(progress_spy.at(0).at(1).toInt(), 3);
    EXPECT_EQ(progress_spy.at(1).at(0).toInt(), 2);
    EXPECT_EQ(progress_spy.at(2).at(0).toInt(), 3);
    EXPECT_EQ(progress_spy.at(2).at(1).toInt(), 3);

    ASSERT_EQ(synced_spy.count(), 1);
    const auto synced_params = synced_spy.at(0).at(0).value<QList<ParamEntry>>();
    ASSERT_EQ(synced_params.size(), 3);
    ASSERT_EQ(mgr.parameters().size(), 3);

    const auto p0 = mgr.findParameter(QStringLiteral("ARMING_CHECK"));
    ASSERT_TRUE(p0.has_value());
    EXPECT_FLOAT_EQ(p0->value, 1.0f);
    EXPECT_EQ(p0->type, static_cast<quint8>(MAV_PARAM_TYPE_INT8));
    EXPECT_EQ(p0->index, 0U);

    const auto p2 = mgr.findParameter(QStringLiteral("SIXTEEN_CHAR_PRM"));
    ASSERT_TRUE(p2.has_value());
    EXPECT_FLOAT_EQ(p2->value, 500.5f);
    EXPECT_EQ(p2->type, static_cast<quint8>(MAV_PARAM_TYPE_REAL32));
    EXPECT_EQ(p2->index, 2U);

    EXPECT_FALSE(mgr.findParameter(QStringLiteral("MISSING")).has_value());
}

TEST(ParameterManagerTest, RetriesMissingParameterIndicesAndTimesOutOnUnrecoverableLoss) {
    // Null session & no-target guards
    {
        ParameterManager null_mgr(nullptr);
        QSignalSpy null_timeout(&null_mgr, &ParameterManager::parameterSyncTimedOut);
        ASSERT_TRUE(null_timeout.isValid());
        null_mgr.requestAllParameters();
        EXPECT_FALSE(null_mgr.isSyncing());
        EXPECT_EQ(null_timeout.count(), 1);

        MavlinkSession no_target_session;
        ParameterManager no_target_mgr(&no_target_session);
        QSignalSpy no_target_timeout(&no_target_mgr, &ParameterManager::parameterSyncTimedOut);
        ASSERT_TRUE(no_target_timeout.isValid());
        no_target_mgr.requestAllParameters();
        EXPECT_FALSE(no_target_mgr.isSyncing());
        EXPECT_EQ(no_target_timeout.count(), 1);
    }

    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    ParameterManager mgr(&session);
    mgr.setRetryIntervalMs(35);

    QSignalSpy synced_spy(&mgr, &ParameterManager::parametersSynced);
    QSignalSpy timeout_spy(&mgr, &ParameterManager::parameterSyncTimedOut);
    ASSERT_TRUE(synced_spy.isValid());
    ASSERT_TRUE(timeout_spy.isValid());

    // Case A: indices 0 and 2 arrive, index 1 dropped, then recovered via PARAM_REQUEST_READ
    mgr.requestAllParameters();
    transport.clearSent();

    transport.simulateReceive(
        makeParamValue(vehicle_tx, "P_ZERO", 10.0f, MAV_PARAM_TYPE_REAL32, 3U, 0U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "P_TWO", 20.0f, MAV_PARAM_TYPE_REAL32, 3U, 2U));

    auto has_read_for_index_1 = [&transport]() {
        for (const auto& m : transport.decodeSentMessages()) {
            if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
                mavlink_param_request_read_t req{};
                mavlink_msg_param_request_read_decode(&m, &req);
                if (req.param_index == 1) {
                    return true;
                }
            }
        }
        return false;
    };

    ASSERT_TRUE(waitUntil(has_read_for_index_1, 800));
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
            mavlink_param_request_read_t req{};
            mavlink_msg_param_request_read_decode(&m, &req);
            EXPECT_EQ(req.target_system, 1U);
            EXPECT_EQ(req.target_component, static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
            EXPECT_EQ(req.param_index, 1);
            for (const char ch : req.param_id) {
                EXPECT_EQ(ch, '\0');
            }
        }
    }
    EXPECT_EQ(synced_spy.count(), 0);
    EXPECT_TRUE(mgr.isSyncing());

    // Recover missing index 1
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "P_ONE", 15.0f, MAV_PARAM_TYPE_REAL32, 3U, 1U));
    EXPECT_EQ(synced_spy.count(), 1);
    EXPECT_EQ(timeout_spy.count(), 0);
    EXPECT_FALSE(mgr.isSyncing());
    EXPECT_EQ(mgr.parameters().size(), 3);

    // Case B: index 1 remains unrecoverable -> <= 3 retry rounds then parameterSyncTimedOut({1}, ...)
    synced_spy.clear();
    timeout_spy.clear();
    transport.clearSent();

    mgr.requestAllParameters();
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "P_ZERO", 10.0f, MAV_PARAM_TYPE_REAL32, 3U, 0U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "P_TWO", 20.0f, MAV_PARAM_TYPE_REAL32, 3U, 2U));

    ASSERT_TRUE(waitUntil([&timeout_spy]() { return timeout_spy.count() >= 1; }, 1000));
    EXPECT_FALSE(mgr.isSyncing());
    EXPECT_EQ(synced_spy.count(), 0);
    ASSERT_EQ(timeout_spy.count(), 1);
    const auto missing = timeout_spy.at(0).at(0).value<QList<quint16>>();
    EXPECT_EQ(missing, (QList<quint16>{1U}));
    EXPECT_FALSE(timeout_spy.at(0).at(1).toString().isEmpty());

    int read_retries_for_1 = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
            mavlink_param_request_read_t req{};
            mavlink_msg_param_request_read_decode(&m, &req);
            if (req.param_index == 1) {
                ++read_retries_for_1;
            }
        }
    }
    EXPECT_EQ(read_retries_for_1, 3);

    // Case C: zero PARAM_VALUE responses -> total_count_ == 0 -> retries PARAM_REQUEST_LIST <= 3 then times out
    timeout_spy.clear();
    transport.clearSent();
    mgr.requestAllParameters();
    ASSERT_TRUE(waitUntil([&timeout_spy]() { return timeout_spy.count() >= 1; }, 1000));
    EXPECT_FALSE(mgr.isSyncing());
    ASSERT_EQ(timeout_spy.count(), 1);
    EXPECT_TRUE(timeout_spy.at(0).at(0).value<QList<quint16>>().isEmpty());

    int list_attempts = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
            ++list_attempts;
        }
    }
    EXPECT_EQ(list_attempts, 4); // 1 initial + 3 retries
}

TEST(ParameterManagerTest, SetParameterSendsParamSetAndHandlesConfirmationAndTimeout) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));
    transport.clearSent();

    ParameterManager mgr(&session);
    mgr.setRetryIntervalMs(35);

    QSignalSpy updated_spy(&mgr, &ParameterManager::parameterUpdated);
    QSignalSpy failed_spy(&mgr, &ParameterManager::parameterWriteFailed);
    ASSERT_TRUE(updated_spy.isValid());
    ASSERT_TRUE(failed_spy.isValid());

    // Invalid writes rejected immediately
    mgr.setParameter(QString(), 1.0f);
    mgr.setParameter(QStringLiteral("TOO_LONG_PARAM_17"), 1.0f);
    mgr.setParameter(QStringLiteral("BAD_NAN"), std::numeric_limits<float>::quiet_NaN());
    mgr.setParameter(QStringLiteral("BAD_INF"), std::numeric_limits<float>::infinity());
    EXPECT_EQ(failed_spy.count(), 4);
    EXPECT_TRUE(transport.decodeSentMessages().empty());
    failed_spy.clear();

    // Confirmed single write
    mgr.setParameter(QStringLiteral("WPNAV_SPEED"), 650.0f, MAV_PARAM_TYPE_REAL32);
    auto sent = transport.decodeSentMessages();
    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(sent[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_PARAM_SET));
    {
        mavlink_param_set_t ps{};
        mavlink_msg_param_set_decode(&sent[0], &ps);
        EXPECT_EQ(ps.target_system, 1U);
        EXPECT_EQ(ps.target_component, static_cast<std::uint8_t>(MAV_COMP_ID_AUTOPILOT1));
        EXPECT_FLOAT_EQ(ps.param_value, 650.0f);
        EXPECT_EQ(ps.param_type, static_cast<std::uint8_t>(MAV_PARAM_TYPE_REAL32));
        EXPECT_STREQ(ps.param_id, "WPNAV_SPEED");
    }

    transport.simulateReceive(
        makeParamValue(vehicle_tx, "WPNAV_SPEED", 650.0f, MAV_PARAM_TYPE_REAL32, 1U, 0U));
    ASSERT_EQ(updated_spy.count(), 1);
    EXPECT_EQ(updated_spy.at(0).at(0).value<ParamEntry>().name, QStringLiteral("WPNAV_SPEED"));
    EXPECT_FLOAT_EQ(updated_spy.at(0).at(0).value<ParamEntry>().value, 650.0f);
    EXPECT_EQ(failed_spy.count(), 0);

    // Unacknowledged write times out after 3 retries
    transport.clearSent();
    updated_spy.clear();
    mgr.setParameter(QStringLiteral("RTL_ALT"), 2500.0f, MAV_PARAM_TYPE_INT32);

    ASSERT_TRUE(waitUntil([&failed_spy]() { return failed_spy.count() >= 1; }, 1000));
    ASSERT_EQ(failed_spy.count(), 1);
    EXPECT_EQ(failed_spy.at(0).at(0).toString(), QStringLiteral("RTL_ALT"));
    EXPECT_EQ(updated_spy.count(), 0);

    int param_set_count = 0;
    for (const auto& m : transport.decodeSentMessages()) {
        if (m.msgid == MAVLINK_MSG_ID_PARAM_SET) {
            ++param_set_count;
        }
    }
    EXPECT_EQ(param_set_count, 4); // 1 initial + 3 retries

    // Sequential queue for 5 concurrent writes (geofence batch)
    failed_spy.clear();
    updated_spy.clear();
    transport.clearSent();

    const QList<QPair<QString, float>> batch{
        {QStringLiteral("FENCE_ENABLE"), 1.0f},
        {QStringLiteral("FENCE_TYPE"), 3.0f},
        {QStringLiteral("FENCE_ACTION"), 1.0f},
        {QStringLiteral("FENCE_ALT_MAX"), 120.0f},
        {QStringLiteral("FENCE_RADIUS"), 300.0f},
    };
    for (const auto& item : batch) {
        mgr.setParameter(item.first, item.second);
    }

    // Only the first write is in-flight initially
    ASSERT_EQ(transport.decodeSentMessages().size(), 1U);

    for (int i = 0; i < batch.size(); ++i) {
        const auto msgs = transport.decodeSentMessages();
        ASSERT_EQ(msgs.size(), static_cast<std::size_t>(i + 1));
        mavlink_param_set_t ps{};
        mavlink_msg_param_set_decode(&msgs[static_cast<std::size_t>(i)], &ps);
        EXPECT_EQ(QString::fromLatin1(ps.param_id), batch[i].first);

        transport.simulateReceive(makeParamValue(
            vehicle_tx, batch[i].first.toUtf8(), batch[i].second, MAV_PARAM_TYPE_REAL32, 5U, static_cast<std::uint16_t>(i)));
    }
    EXPECT_EQ(updated_spy.count(), 5);
    EXPECT_EQ(failed_spy.count(), 0);
}

TEST(ParameterManagerTest, ExportsParsesAndDiffsParamFiles) {
    FakeTransport transport(true);
    MavlinkSession session;
    session.attachTransport(&transport);

    mavlink_status_t vehicle_tx{};
    transport.simulateReceive(makeVehicleHeartbeat(vehicle_tx));

    ParameterManager mgr(&session);
    mgr.setRetryIntervalMs(40);
    mgr.requestAllParameters();

    transport.simulateReceive(
        makeParamValue(vehicle_tx, "Z_PARAM", 3.5f, MAV_PARAM_TYPE_INT16, 3U, 0U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "A_PARAM", 100.0f, MAV_PARAM_TYPE_REAL32, 3U, 1U));
    transport.simulateReceive(
        makeParamValue(vehicle_tx, "M_PARAM", 0.00001f, MAV_PARAM_TYPE_REAL32, 3U, 2U));
    ASSERT_FALSE(mgr.isSyncing());

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    const QString export_path = temp_dir.filePath(QStringLiteral("exported.param"));
    QString err = QStringLiteral("stale");
    ASSERT_TRUE(mgr.exportParamFile(export_path, &err));
    EXPECT_TRUE(err.isEmpty());

    QFile exported_file(export_path);
    ASSERT_TRUE(exported_file.open(QIODevice::ReadOnly | QIODevice::Text));
    const QString exported_text = QString::fromUtf8(exported_file.readAll());
    EXPECT_TRUE(exported_text.startsWith(QStringLiteral("# SAR-GCS ArduCopter Parameters")));

    const auto parsed_export = ParameterManager::parseParamFile(export_path, &err);
    EXPECT_TRUE(err.isEmpty());
    ASSERT_EQ(parsed_export.size(), 3);
    EXPECT_EQ(parsed_export[0].name, QStringLiteral("A_PARAM"));
    EXPECT_EQ(parsed_export[1].name, QStringLiteral("M_PARAM"));
    EXPECT_EQ(parsed_export[2].name, QStringLiteral("Z_PARAM"));
    EXPECT_FLOAT_EQ(parsed_export[0].value, 100.0f);
    EXPECT_NEAR(parsed_export[1].value, 0.00001f, 1e-7f);
    EXPECT_FLOAT_EQ(parsed_export[2].value, 3.5f);

    // Parse comments, whitespace/tab fallback, and syntax error detection
    const QString mixed_path = temp_dir.filePath(QStringLiteral("mixed.param"));
    {
        QFile f(mixed_path);
        ASSERT_TRUE(f.open(QIODevice::WriteOnly | QIODevice::Truncate));
        f.write("# header\n"
                "; semicolon comment\n"
                "\n"
                "  A_PARAM , 100.0  \n"
                "M_PARAM\t0.000015\n"
                "Z_PARAM,4.0\n"
                "NEW_PARAM,7.25\n");
    }
    const auto diffs = mgr.diffAgainstFile(mixed_path, &err);
    EXPECT_TRUE(err.isEmpty());
    ASSERT_EQ(diffs.size(), 2);
    EXPECT_EQ(diffs[0].name, QStringLiteral("NEW_PARAM"));
    EXPECT_FALSE(diffs[0].exists_on_vehicle);
    EXPECT_FLOAT_EQ(diffs[0].file_value, 7.25f);

    EXPECT_EQ(diffs[1].name, QStringLiteral("Z_PARAM"));
    EXPECT_TRUE(diffs[1].exists_on_vehicle);
    EXPECT_FLOAT_EQ(diffs[1].current_value, 3.5f);
    EXPECT_FLOAT_EQ(diffs[1].file_value, 4.0f);

    // Import dispatches PARAM_SET only for the 2 diffs and preserves Z_PARAM type
    transport.clearSent();
    ASSERT_TRUE(mgr.importParamFile(mixed_path, &err));
    EXPECT_TRUE(err.isEmpty());

    // Confirm first queued write so second dispatches
    ASSERT_EQ(transport.decodeSentMessages().size(), 1U);
    {
        mavlink_param_set_t ps1{};
        mavlink_msg_param_set_decode(&transport.decodeSentMessages()[0], &ps1);
        EXPECT_STREQ(ps1.param_id, "NEW_PARAM");
        EXPECT_FLOAT_EQ(ps1.param_value, 7.25f);
        EXPECT_EQ(ps1.param_type, static_cast<std::uint8_t>(MAV_PARAM_TYPE_REAL32));
        transport.simulateReceive(
            makeParamValue(vehicle_tx, "NEW_PARAM", 7.25f, MAV_PARAM_TYPE_REAL32, 4U, 3U));
    }
    ASSERT_EQ(transport.decodeSentMessages().size(), 2U);
    {
        mavlink_param_set_t ps2{};
        mavlink_msg_param_set_decode(&transport.decodeSentMessages()[1], &ps2);
        EXPECT_STREQ(ps2.param_id, "Z_PARAM");
        EXPECT_FLOAT_EQ(ps2.param_value, 4.0f);
        EXPECT_EQ(ps2.param_type, static_cast<std::uint8_t>(MAV_PARAM_TYPE_INT16));
        transport.simulateReceive(
            makeParamValue(vehicle_tx, "Z_PARAM", 4.0f, MAV_PARAM_TYPE_INT16, 4U, 0U));
    }

    // Invalid file syntax and missing file return false / error_out
    const QString bad_path = temp_dir.filePath(QStringLiteral("bad.param"));
    {
        QFile f(bad_path);
        ASSERT_TRUE(f.open(QIODevice::WriteOnly | QIODevice::Truncate));
        f.write("A_PARAM,not_a_number\n");
    }
    EXPECT_TRUE(ParameterManager::parseParamFile(bad_path, &err).isEmpty());
    EXPECT_FALSE(err.isEmpty());
    EXPECT_FALSE(mgr.importParamFile(bad_path, &err));
    EXPECT_FALSE(err.isEmpty());

    const QString empty_valid_path = temp_dir.filePath(QStringLiteral("empty.param"));
    {
        QFile f(empty_valid_path);
        ASSERT_TRUE(f.open(QIODevice::WriteOnly | QIODevice::Truncate));
        f.write("# Only comments\n\n");
    }
    err = QStringLiteral("stale");
    EXPECT_TRUE(ParameterManager::parseParamFile(empty_valid_path, &err).isEmpty());
    EXPECT_TRUE(err.isEmpty());
}

} // namespace
