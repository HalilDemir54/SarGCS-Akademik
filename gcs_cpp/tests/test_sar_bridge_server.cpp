#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <QAbstractSocket>
#include <QByteArray>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHostAddress>
#include <QImage>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QSet>
#include <QSignalSpy>
#include <QStandardPaths>
#include <QString>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTest>

#include <gtest/gtest.h>

#include "core/sar/sar_bridge_server.hpp"
#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "sar_protocol/framing.hpp"
#include "sar_protocol/messages.hpp"
#include "sar_protocol/types.hpp"

namespace {

using sar::gcs::SarBridgeServer;
using sar::gcs::SarDetectionStore;
using sar::gcs::SarIngestionResult;
using sar::geo::CameraMount;
using sar::geo::MountFrame;
using sar::geo::NormalizedBbox;
using sar::geo::ProjectionMode;
using sar::msg::DetectionAck;
using sar::msg::DetectionAckStatus;
using sar::msg::DetectionEvent;
using sar::msg::ErrorFrame;
using sar::msg::PiHealth;
using sar::msg::TimeSyncReq;
using sar::msg::TimeSyncResp;
using sar::msg::VisionCmd;
using sar::msg::VisionCmdAck;
using sar::msg::VisionCmdAction;
using sar::wire::FrameDecoder;
using sar::wire::MessageType;
using sar::wire::RawFrame;

QByteArray toQByteArray(const std::vector<std::uint8_t>& bytes) {
    return QByteArray(reinterpret_cast<const char*>(bytes.data()),
                      static_cast<qsizetype>(bytes.size()));
}

template <typename T>
QByteArray encodeSarFrame(MessageType type,
                          const sar::Result<std::string>& json_res,
                          const QByteArray& payload = QByteArray()) {
    if (!json_res.ok()) {
        ADD_FAILURE() << "JSON serialization failed: " << json_res.error.message;
        return {};
    }
    const std::span<const std::uint8_t> payload_span =
        payload.isEmpty()
            ? std::span<const std::uint8_t>{}
            : std::span<const std::uint8_t>(
                  reinterpret_cast<const std::uint8_t*>(payload.constData()),
                  static_cast<std::size_t>(payload.size()));
    const auto framed = sar::wire::encodeFrame(type, *json_res.value, payload_span);
    if (!framed.ok()) {
        ADD_FAILURE() << "Frame encoding failed: " << framed.error.message;
        return {};
    }
    return toQByteArray(*framed.value);
}

bool waitForDecodedFrames(QTcpSocket& socket,
                          FrameDecoder& decoder,
                          std::vector<RawFrame>& out_frames,
                          std::size_t min_count,
                          int timeout_ms = 2000) {
    return QTest::qWaitFor([&]() {
        if (socket.bytesAvailable() > 0) {
            const QByteArray chunk = socket.readAll();
            const auto res = decoder.feed(std::span<const std::uint8_t>(
                reinterpret_cast<const std::uint8_t*>(chunk.constData()),
                static_cast<std::size_t>(chunk.size())));
            if (!res.ok()) {
                ADD_FAILURE() << "Client decoder error: " << res.error.message;
                return false;
            }
            for (const RawFrame& f : *res.value) {
                out_frames.push_back(f);
            }
        }
        return out_frames.size() >= min_count;
    }, timeout_ms);
}

DetectionEvent makeEvent(const std::string& uuid, const QByteArray& jpeg, bool valid_sha = true) {
    DetectionEvent ev{};
    ev.event_uuid = uuid;
    ev.track_id = 11;
    ev.ts_capture_ms = 1'700'000'100'000LL;
    ev.ts_send_ms = 1'700'000'100'040LL;
    ev.vehicle_lat = 40.905125;
    ev.vehicle_lon = 29.277744;
    ev.rel_alt_m = 32.0;
    ev.yaw_deg = 90.0;
    ev.roll_deg = 0.5;
    ev.pitch_deg = -1.5;
    ev.target_lat = 40.905150;
    ev.target_lon = 29.277780;
    ev.camera_mount = CameraMount{-75.0, 0.0, 0.0, MountFrame::BodyFixed};
    ev.confidence = 0.91;
    ev.bbox_norm = NormalizedBbox{0.40, 0.35, 0.12, 0.22};
    ev.geo_mode = ProjectionMode::AttitudeCompensated;
    ev.model_name = "yolo11n_sar";
    ev.jpeg_size = static_cast<std::uint32_t>(jpeg.size());
    if (valid_sha) {
        ev.payload_sha256 = QString::fromLatin1(
            QCryptographicHash::hash(jpeg, QCryptographicHash::Sha256).toHex().toUpper())
                                .toStdString();
    } else {
        ev.payload_sha256 = std::string(64, '0');
    }
    return ev;
}

PiHealth makeHealth(double fps = 24.5) {
    PiHealth h{};
    h.ts_ms = 1'700'000'101'000LL;
    h.fps = fps;
    h.cpu_temp_c = 57.3;
    h.cpu_load_pct = 48.0;
    h.mem_pct = 55.2;
    h.unsynced_count = 2;
    h.wifi_rssi_dbm = -61;
    h.camera_ok = true;
    h.mavlink_ok = true;
    h.active_model = "yolo11n_sar";
    h.dedup_radius_m = 5.0;
    h.camera_mount = CameraMount{-75.0, 0.0, 0.0, MountFrame::BodyFixed};
    return h;
}

TEST(SarBridgeServerTest, RespondsToTimeSyncAndLogsPiHealthAndIngestsDetectionAcrossFragmentedChunks) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("sessions/sar_detections.sqlite"));
    const QString captures_dir = temp_dir.filePath(QStringLiteral("captures"));

    SarDetectionStore store(db_path, captures_dir);
    ASSERT_TRUE(store.open());

    SarBridgeServer server(&store);
    server.setSessionIdProvider([]() -> qint64 { return 77; });
    EXPECT_FALSE(server.isListening());
    EXPECT_FALSE(server.hasClient());
    EXPECT_TRUE(server.peerAddressString().isEmpty());
    EXPECT_FALSE(server.estimatedClockOffsetMs().has_value());

    QString start_err;
    ASSERT_TRUE(server.start(QHostAddress::LocalHost, 0, &start_err)) << start_err.toStdString();
    EXPECT_TRUE(server.isListening());
    ASSERT_NE(server.serverPort(), 0U);

    QSignalSpy connected_spy(&server, &SarBridgeServer::clientConnected);
    QSignalSpy health_spy(&server, &SarBridgeServer::piHealthReceived);
    QSignalSpy ingested_spy(&server, &SarBridgeServer::detectionIngested);
    QSignalSpy err_spy(&server, &SarBridgeServer::protocolError);

    QTcpSocket client;
    client.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client.state() == QAbstractSocket::ConnectedState &&
               server.hasClient() &&
               connected_spy.count() == 1;
    }, 2000));
    EXPECT_FALSE(server.peerAddressString().isEmpty());

    FrameDecoder client_decoder;
    std::vector<RawFrame> rx_frames;

    // 1. Fragmented TIME_SYNC_REQ sent across multiple event-loop turns
    const TimeSyncReq sync_req{.seq = 9, .t1_client_tx_ms = 1'700'000'000'000LL};
    const QByteArray sync_bytes = encodeSarFrame<TimeSyncReq>(
        MessageType::TimeSyncReq, sar::msg::serializeTimeSyncReq(sync_req));
    ASSERT_FALSE(sync_bytes.isEmpty());

    for (qsizetype i = 0; i < sync_bytes.size(); i += 3) {
        const QByteArray part = sync_bytes.mid(i, 3);
        ASSERT_EQ(client.write(part), part.size());
        client.flush();
        QCoreApplication::processEvents();
    }

    ASSERT_TRUE(waitForDecodedFrames(client, client_decoder, rx_frames, 1));
    EXPECT_EQ(rx_frames[0].msg_type, MessageType::TimeSyncResp);
    const auto sync_resp = sar::msg::deserializeTimeSyncResp(rx_frames[0].header_json);
    ASSERT_TRUE(sync_resp.ok()) << sync_resp.error.message;
    EXPECT_EQ(sync_resp.value->seq, 9U);
    EXPECT_EQ(sync_resp.value->t1_client_tx_ms, sync_req.t1_client_tx_ms);
    EXPECT_GT(sync_resp.value->t2_server_rx_ms, 0);
    EXPECT_GE(sync_resp.value->t3_server_tx_ms, sync_resp.value->t2_server_rx_ms);

    ASSERT_TRUE(server.estimatedClockOffsetMs().has_value());
    ASSERT_TRUE(store.clockOffsetMs().has_value());
    EXPECT_EQ(*store.clockOffsetMs(), *server.estimatedClockOffsetMs());

    // Disable clock offset sync and confirm existing store offset is preserved
    server.setClockOffsetSyncEnabled(false);
    store.setClockOffsetMs(12345);
    const TimeSyncReq sync_req_2{.seq = 10, .t1_client_tx_ms = 1'700'000'001'000LL};
    const QByteArray sync_bytes_2 = encodeSarFrame<TimeSyncReq>(
        MessageType::TimeSyncReq, sar::msg::serializeTimeSyncReq(sync_req_2));
    ASSERT_EQ(client.write(sync_bytes_2), sync_bytes_2.size());
    client.flush();
    ASSERT_TRUE(waitForDecodedFrames(client, client_decoder, rx_frames, 2));
    ASSERT_TRUE(store.clockOffsetMs().has_value());
    EXPECT_EQ(*store.clockOffsetMs(), 12345);
    server.setClockOffsetSyncEnabled(true);

    // 2. Coalesced PI_HEALTH + DETECTION_EVENT in single write
    const PiHealth health = makeHealth(26.2);
    const QByteArray health_frame = encodeSarFrame<PiHealth>(
        MessageType::PiHealth, sar::msg::serializePiHealth(health));

    const QByteArray jpeg = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "sar-bridge-jpeg-payload" "\xFF\xD9");
    const DetectionEvent ev = makeEvent("evt-bridge-001", jpeg, true);
    const QByteArray det_frame = encodeSarFrame<DetectionEvent>(
        MessageType::DetectionEvent, sar::msg::serializeDetectionEvent(ev), jpeg);

    QByteArray coalesced;
    coalesced.append(health_frame);
    coalesced.append(det_frame);
    ASSERT_EQ(client.write(coalesced), coalesced.size());
    client.flush();

    ASSERT_TRUE(waitForDecodedFrames(client, client_decoder, rx_frames, 3));
    EXPECT_EQ(rx_frames[2].msg_type, MessageType::DetectionAck);
    const auto ack1 = sar::msg::deserializeDetectionAck(rx_frames[2].header_json);
    ASSERT_TRUE(ack1.ok()) << ack1.error.message;
    EXPECT_EQ(ack1.value->event_uuid, "evt-bridge-001");
    EXPECT_EQ(ack1.value->status, DetectionAckStatus::Accepted);

    ASSERT_EQ(health_spy.count(), 1);
    ASSERT_EQ(ingested_spy.count(), 1);
    EXPECT_EQ(ingested_spy.at(0).at(0).toString(), QStringLiteral("evt-bridge-001"));
    const auto emitted_res = ingested_spy.at(0).at(1).value<SarIngestionResult>();
    EXPECT_EQ(emitted_res.target_id, 1U);
    EXPECT_TRUE(QFileInfo::exists(emitted_res.saved_image_path));

    const auto stored_rec = store.detectionByUuid(QStringLiteral("evt-bridge-001"));
    ASSERT_TRUE(stored_rec.has_value());
    EXPECT_EQ(stored_rec->session_id, 77);
    {
        QFile f(stored_rec->image_path);
        ASSERT_TRUE(f.open(QIODevice::ReadOnly));
        EXPECT_EQ(f.readAll(), jpeg);
    }
    ASSERT_TRUE(store.latestPiHealth().has_value());
    EXPECT_DOUBLE_EQ(store.latestPiHealth()->fps, 26.2);

    // 3. Duplicate resend -> DUPLICATE_ACK without creating second target/detection
    ASSERT_EQ(client.write(det_frame), det_frame.size());
    client.flush();
    ASSERT_TRUE(waitForDecodedFrames(client, client_decoder, rx_frames, 4));
    EXPECT_EQ(rx_frames[3].msg_type, MessageType::DetectionAck);
    const auto ack2 = sar::msg::deserializeDetectionAck(rx_frames[3].header_json);
    ASSERT_TRUE(ack2.ok());
    EXPECT_EQ(ack2.value->status, DetectionAckStatus::DuplicateAck);
    EXPECT_EQ(store.targets().size(), 1);
    EXPECT_EQ(store.allDetections().size(), 1);
    EXPECT_EQ(err_spy.count(), 0);

    server.stop();
    store.close();
}

TEST(SarBridgeServerTest, RejectsSha256MismatchAndMalformedSar1FramesSafely) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    SarDetectionStore store(temp_dir.filePath(QStringLiteral("sar.sqlite")),
                            temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    SarBridgeServer server(&store);
    ASSERT_TRUE(server.start(QHostAddress::LocalHost, 0));

    QSignalSpy err_spy(&server, &SarBridgeServer::protocolError);
    QSignalSpy ingested_spy(&server, &SarBridgeServer::detectionIngested);
    QSignalSpy disc_spy(&server, &SarBridgeServer::clientDisconnected);
    QSignalSpy conn_spy(&server, &SarBridgeServer::clientConnected);
    QSignalSpy health_spy(&server, &SarBridgeServer::piHealthReceived);

    QTcpSocket client1;
    client1.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client1.state() == QAbstractSocket::ConnectedState && server.hasClient();
    }, 2000));

    FrameDecoder dec1;
    std::vector<RawFrame> rx1;

    // 1. Tampered payload with mismatching SHA-256 -> Rejected + PAYLOAD_SHA256_MISMATCH
    const QByteArray tampered_jpeg = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "tampered" "\xFF\xD9");
    const DetectionEvent bad_sha_ev = makeEvent("evt-tampered-001", tampered_jpeg, false);
    const QByteArray bad_sha_frame = encodeSarFrame<DetectionEvent>(
        MessageType::DetectionEvent, sar::msg::serializeDetectionEvent(bad_sha_ev), tampered_jpeg);
    ASSERT_EQ(client1.write(bad_sha_frame), bad_sha_frame.size());
    client1.flush();

    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 1));
    EXPECT_EQ(rx1[0].msg_type, MessageType::DetectionAck);
    const auto ack = sar::msg::deserializeDetectionAck(rx1[0].header_json);
    ASSERT_TRUE(ack.ok());
    EXPECT_EQ(ack.value->event_uuid, "evt-tampered-001");
    EXPECT_EQ(ack.value->status, DetectionAckStatus::Rejected);
    EXPECT_EQ(ack.value->error_code, "PAYLOAD_SHA256_MISMATCH");
    EXPECT_TRUE(store.allDetections().isEmpty());
    EXPECT_TRUE(store.targets().isEmpty());
    EXPECT_EQ(ingested_spy.count(), 0);
    EXPECT_GE(err_spy.count(), 1);

    // 2. Unexpected server-side frame -> ErrorFrame("UNEXPECTED_MESSAGE_TYPE"), connection stays open
    const TimeSyncResp bogus_resp{
        .seq = 1,
        .t1_client_tx_ms = 100,
        .t2_server_rx_ms = 200,
        .t3_server_tx_ms = 201,
    };
    const QByteArray unexpected_frame = encodeSarFrame<TimeSyncResp>(
        MessageType::TimeSyncResp, sar::msg::serializeTimeSyncResp(bogus_resp));
    ASSERT_EQ(client1.write(unexpected_frame), unexpected_frame.size());
    client1.flush();

    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 2));
    EXPECT_EQ(rx1[1].msg_type, MessageType::ErrorFrame);
    const auto unexpected_ef = sar::msg::deserializeErrorFrame(rx1[1].header_json);
    ASSERT_TRUE(unexpected_ef.ok()) << unexpected_ef.error.message;
    EXPECT_EQ(unexpected_ef.value->code, "UNEXPECTED_MESSAGE_TYPE");
    EXPECT_TRUE(server.hasClient());

    // 3. Malformed DetectionEvent JSON -> ErrorFrame, connection stays open
    const QByteArray bad_det_json = encodeSarFrame<DetectionEvent>(
        MessageType::DetectionEvent, sar::Result<std::string>::makeOk("{bad-json"));
    ASSERT_EQ(client1.write(bad_det_json), bad_det_json.size());
    client1.flush();

    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 3));
    EXPECT_EQ(rx1[2].msg_type, MessageType::ErrorFrame);
    const auto json_ef = sar::msg::deserializeErrorFrame(rx1[2].header_json);
    ASSERT_TRUE(json_ef.ok()) << json_ef.error.message;
    EXPECT_EQ(json_ef.value->code, "INVALID_JSON");
    EXPECT_TRUE(server.hasClient());

    // 4. Malformed SAR1 framing garbage ("BAD!") -> ErrorFrame + client drop, server stays alive
    const QByteArray garbage = QByteArrayLiteral("BAD!junk-bytes");
    ASSERT_EQ(client1.write(garbage), garbage.size());
    client1.flush();

    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 4));
    EXPECT_EQ(rx1[3].msg_type, MessageType::ErrorFrame);
    const auto ef = sar::msg::deserializeErrorFrame(rx1[3].header_json);
    ASSERT_TRUE(ef.ok()) << ef.error.message;
    EXPECT_EQ(ef.value->code, "INVALID_MAGIC");

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return !server.hasClient() && disc_spy.count() >= 1;
    }, 2000));
    EXPECT_TRUE(server.isListening());

    // 5. Subsequent fresh client succeeds cleanly
    QTcpSocket client2;
    client2.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client2.state() == QAbstractSocket::ConnectedState &&
               server.hasClient() &&
               conn_spy.count() == 2;
    }, 2000));

    const QByteArray ok_health = encodeSarFrame<PiHealth>(
        MessageType::PiHealth, sar::msg::serializePiHealth(makeHealth(30.0)));
    ASSERT_EQ(client2.write(ok_health), ok_health.size());
    client2.flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return health_spy.count() == 1; }, 2000));
    ASSERT_TRUE(store.latestPiHealth().has_value());
    EXPECT_DOUBLE_EQ(store.latestPiHealth()->fps, 30.0);

    // 6. Closed store yields DetectionAck(Rejected, "STORE_UNAVAILABLE") cleanly
    store.close();
    const QByteArray valid_jpg = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "closed-store" "\xFF\xD9");
    const DetectionEvent closed_ev = makeEvent("evt-closed-store", valid_jpg, true);
    const QByteArray closed_frame = encodeSarFrame<DetectionEvent>(
        MessageType::DetectionEvent, sar::msg::serializeDetectionEvent(closed_ev), valid_jpg);
    ASSERT_EQ(client2.write(closed_frame), closed_frame.size());
    client2.flush();

    FrameDecoder dec2;
    std::vector<RawFrame> rx2;
    ASSERT_TRUE(waitForDecodedFrames(client2, dec2, rx2, 1));
    EXPECT_EQ(rx2[0].msg_type, MessageType::DetectionAck);
    const auto closed_ack = sar::msg::deserializeDetectionAck(rx2[0].header_json);
    ASSERT_TRUE(closed_ack.ok());
    EXPECT_EQ(closed_ack.value->status, DetectionAckStatus::Rejected);
    EXPECT_EQ(closed_ack.value->error_code, "STORE_UNAVAILABLE");

    server.stop();
}

TEST(SarBridgeServerTest, SendsVisionCmdReceivesAckHandlesTimeoutAndReplacesStaleClient) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    SarDetectionStore store(temp_dir.filePath(QStringLiteral("sar.sqlite")),
                            temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    SarBridgeServer server(&store);
    ASSERT_TRUE(server.start(QHostAddress::LocalHost, 0));

    // Sending command without a client or with invalid JSON returns empty string cleanly
    EXPECT_TRUE(server.sendVisionCommand(VisionCmdAction::CaptureNow).isEmpty());

    // Port conflict check: second server fails cleanly with error_out populated
    SarBridgeServer conflict_server(&store);
    QString conflict_err;
    EXPECT_FALSE(conflict_server.start(QHostAddress::LocalHost, server.serverPort(), &conflict_err));
    EXPECT_FALSE(conflict_err.isEmpty());

    QSignalSpy ack_spy(&server, &SarBridgeServer::visionCommandAcked);
    QSignalSpy conn_spy(&server, &SarBridgeServer::clientConnected);
    QSignalSpy disc_spy(&server, &SarBridgeServer::clientDisconnected);

    QTcpSocket client1;
    client1.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client1.state() == QAbstractSocket::ConnectedState && server.hasClient();
    }, 2000));

    // 1. Send SET_CAMERA_MOUNT command and receive VISION_CMD_ACK
    const QString mount_params =
        QStringLiteral(R"({"pitch_deg":-60.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"})");
    const QString cmd1 = server.sendVisionCommand(VisionCmdAction::SetCameraMount, mount_params);
    ASSERT_FALSE(cmd1.isEmpty());

    FrameDecoder dec1;
    std::vector<RawFrame> rx1;
    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 1));
    EXPECT_EQ(rx1[0].msg_type, MessageType::VisionCmd);
    const auto parsed_cmd = sar::msg::deserializeVisionCmd(rx1[0].header_json);
    ASSERT_TRUE(parsed_cmd.ok()) << parsed_cmd.error.message;
    EXPECT_EQ(parsed_cmd.value->cmd_id, cmd1.toStdString());
    EXPECT_EQ(parsed_cmd.value->action, VisionCmdAction::SetCameraMount);

    const QJsonDocument expected_params = QJsonDocument::fromJson(mount_params.toUtf8());
    const QJsonDocument actual_params =
        QJsonDocument::fromJson(QByteArray::fromStdString(parsed_cmd.value->params_json));
    EXPECT_EQ(actual_params.object(), expected_params.object());

    const VisionCmdAck cmd1_ack{
        .cmd_id = cmd1.toStdString(),
        .accepted = true,
        .message = "Mount updated",
    };
    const QByteArray ack1_frame = encodeSarFrame<VisionCmdAck>(
        MessageType::VisionCmdAck, sar::msg::serializeVisionCmdAck(cmd1_ack));
    ASSERT_EQ(client1.write(ack1_frame), ack1_frame.size());
    client1.flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return ack_spy.count() == 1; }, 2000));
    EXPECT_EQ(ack_spy.at(0).at(0).toString(), cmd1);
    EXPECT_TRUE(ack_spy.at(0).at(1).toBool());
    EXPECT_EQ(ack_spy.at(0).at(2).toString(), QStringLiteral("Mount updated"));

    // 2. Command timeout when client does not reply
    server.setVisionCommandTimeoutMs(80);
    const QString cmd2 = server.sendVisionCommand(VisionCmdAction::CaptureNow);
    ASSERT_FALSE(cmd2.isEmpty());
    ASSERT_TRUE(waitForDecodedFrames(client1, dec1, rx1, 2));

    ASSERT_TRUE(QTest::qWaitFor([&]() { return ack_spy.count() == 2; }, 2000));
    EXPECT_EQ(ack_spy.at(1).at(0).toString(), cmd2);
    EXPECT_FALSE(ack_spy.at(1).at(1).toBool());
    EXPECT_EQ(ack_spy.at(1).at(2).toString(), QStringLiteral("Zaman aşımı"));

    // 3. Stale client replacement fails in-flight command and attaches new socket cleanly
    server.setVisionCommandTimeoutMs(5000);
    const QString cmd3 = server.sendVisionCommand(VisionCmdAction::Pause);
    ASSERT_FALSE(cmd3.isEmpty());

    QTcpSocket client2;
    client2.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client2.state() == QAbstractSocket::ConnectedState &&
               conn_spy.count() == 2 &&
               ack_spy.count() == 3;
    }, 2000));
    EXPECT_TRUE(server.hasClient());
    EXPECT_GE(disc_spy.count(), 1);
    EXPECT_EQ(ack_spy.at(2).at(0).toString(), cmd3);
    EXPECT_FALSE(ack_spy.at(2).at(1).toBool());
    EXPECT_EQ(ack_spy.at(2).at(2).toString(), QStringLiteral("Bağlantı kesildi"));

    // Invalid params JSON returns empty string without scheduling timeout
    EXPECT_TRUE(server.sendVisionCommand(VisionCmdAction::SetCameraMount, QStringLiteral("{bad")).isEmpty());

    // New client receives subsequent commands and replies with VISION_CMD_ACK
    const QString cmd4 = server.sendVisionCommand(VisionCmdAction::Resume);
    ASSERT_FALSE(cmd4.isEmpty());
    FrameDecoder dec2;
    std::vector<RawFrame> rx2;
    ASSERT_TRUE(waitForDecodedFrames(client2, dec2, rx2, 1));
    EXPECT_EQ(rx2[0].msg_type, MessageType::VisionCmd);
    const auto cmd4_parsed = sar::msg::deserializeVisionCmd(rx2[0].header_json);
    ASSERT_TRUE(cmd4_parsed.ok());
    EXPECT_EQ(cmd4_parsed.value->cmd_id, cmd4.toStdString());
    EXPECT_EQ(cmd4_parsed.value->action, VisionCmdAction::Resume);

    const VisionCmdAck cmd4_ack{
        .cmd_id = cmd4.toStdString(),
        .accepted = true,
        .message = "Resumed",
    };
    const QByteArray ack4_frame = encodeSarFrame<VisionCmdAck>(
        MessageType::VisionCmdAck, sar::msg::serializeVisionCmdAck(cmd4_ack));
    ASSERT_EQ(client2.write(ack4_frame), ack4_frame.size());
    client2.flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return ack_spy.count() == 4; }, 2000));
    EXPECT_EQ(ack_spy.at(3).at(0).toString(), cmd4);
    EXPECT_TRUE(ack_spy.at(3).at(1).toBool());
    EXPECT_EQ(ack_spy.at(3).at(2).toString(), QStringLiteral("Resumed"));

    // stop() cancels any pending command cleanly
    const QString cmd5 = server.sendVisionCommand(VisionCmdAction::Pause);
    ASSERT_FALSE(cmd5.isEmpty());
    server.stop();
    EXPECT_FALSE(server.isListening());
    EXPECT_FALSE(server.hasClient());
    ASSERT_EQ(ack_spy.count(), 5);
    EXPECT_EQ(ack_spy.at(4).at(0).toString(), cmd5);
    EXPECT_FALSE(ack_spy.at(4).at(1).toBool());
    EXPECT_EQ(ack_spy.at(4).at(2).toString(), QStringLiteral("Bağlantı kesildi"));

    store.close();
}

TEST(SarBridgeServerTest, LiveMockPi5VisionScriptEndToEnd) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("sessions/sar_detections.sqlite"));
    const QString captures_dir = temp_dir.filePath(QStringLiteral("captures"));

    SarDetectionStore store(db_path, captures_dir);
    ASSERT_TRUE(store.open());

    SarBridgeServer server(&store);
    server.setSessionIdProvider([]() -> qint64 { return 88; });
    QString start_err;
    ASSERT_TRUE(server.start(QHostAddress::LocalHost, 0, &start_err)) << start_err.toStdString();
    ASSERT_NE(server.serverPort(), 0U);

    const QString script_path =
        QDir(QStringLiteral(SAR_SOURCE_DIR)).filePath(QStringLiteral("sim/mock_pi5_vision.py"));
    ASSERT_TRUE(QFileInfo::exists(script_path))
        << "Expected simulator script at: " << script_path.toStdString();

    QString python_exe = QStandardPaths::findExecutable(QStringLiteral("python"));
    if (python_exe.isEmpty()) {
        python_exe = QStandardPaths::findExecutable(QStringLiteral("python3"));
    }
    ASSERT_FALSE(python_exe.isEmpty()) << "Python 3 executable not found in PATH";

    QSignalSpy conn_spy(&server, &SarBridgeServer::clientConnected);
    QSignalSpy health_spy(&server, &SarBridgeServer::piHealthReceived);
    QSignalSpy ingested_spy(&server, &SarBridgeServer::detectionIngested);
    QSignalSpy ack_spy(&server, &SarBridgeServer::visionCommandAcked);
    QSignalSpy err_spy(&server, &SarBridgeServer::protocolError);

    QProcess proc;
    proc.setProcessChannelMode(QProcess::MergedChannels);

    struct ProcessCleanupGuard {
        QProcess& process;
        explicit ProcessCleanupGuard(QProcess& p) : process(p) {}
        ProcessCleanupGuard(const ProcessCleanupGuard&) = delete;
        ProcessCleanupGuard& operator=(const ProcessCleanupGuard&) = delete;
        ~ProcessCleanupGuard() {
            if (process.state() != QProcess::NotRunning) {
                process.kill();
                process.waitForFinished(1000);
            }
        }
    };
    [[maybe_unused]] ProcessCleanupGuard proc_guard(proc);

    const QStringList args{
        script_path,
        QStringLiteral("--host"),
        QStringLiteral("127.0.0.1"),
        QStringLiteral("--port"),
        QString::number(server.serverPort()),
        QStringLiteral("--count"),
        QStringLiteral("2"),
        QStringLiteral("--interval"),
        QStringLiteral("0.05"),
        QStringLiteral("--send-duplicate"),
        QStringLiteral("--send-cluster"),
        QStringLiteral("--wait-cmd-sec"),
        QStringLiteral("1.2"),
    };
    proc.start(python_exe, args);
    ASSERT_TRUE(proc.waitForStarted(5000)) << proc.errorString().toStdString();

    const auto failWithProcOutput = [&]() -> std::string {
        return std::string("mock_pi5_vision.py output:\n") +
               proc.readAllStandardOutput().toStdString();
    };

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return store.targets().size() >= 2 &&
               store.allDetections().size() >= 3 &&
               health_spy.count() >= 1 &&
               ingested_spy.count() >= 4;
    }, 10000))
        << failWithProcOutput();

    const auto targets_before_cmd = store.targets();
    EXPECT_EQ(targets_before_cmd.size(), 2);
    const auto target1 = store.targetById(1U);
    ASSERT_TRUE(target1.has_value());
    EXPECT_EQ(target1->observation_count, 2);

    const QString cmd_params = QStringLiteral(
        R"({"pitch_deg":-60.0,"roll_deg":4.0,"yaw_deg":0.0,"frame":"earth_stabilized"})");
    const QString cmd_id = server.sendVisionCommand(VisionCmdAction::SetCameraMount, cmd_params);
    ASSERT_FALSE(cmd_id.isEmpty());

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        const auto latest_health = store.latestPiHealth();
        return ack_spy.count() >= 1 &&
               latest_health.has_value() &&
               std::abs(latest_health->camera_mount.pitch_deg - (-60.0)) < 1e-6;
    }, 5000))
        << failWithProcOutput();

    EXPECT_EQ(ack_spy.at(0).at(0).toString(), cmd_id);
    EXPECT_TRUE(ack_spy.at(0).at(1).toBool());

    const auto updated_health = store.latestPiHealth();
    ASSERT_TRUE(updated_health.has_value());
    EXPECT_DOUBLE_EQ(updated_health->camera_mount.pitch_deg, -60.0);
    EXPECT_DOUBLE_EQ(updated_health->camera_mount.roll_deg, 4.0);
    EXPECT_DOUBLE_EQ(updated_health->camera_mount.yaw_deg, 0.0);
    EXPECT_EQ(updated_health->camera_mount.frame, MountFrame::EarthStabilized);

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return proc.state() == QProcess::NotRunning;
    }, 5000))
        << failWithProcOutput();
    EXPECT_EQ(proc.exitStatus(), QProcess::NormalExit);
    EXPECT_EQ(proc.exitCode(), 0) << failWithProcOutput();

    EXPECT_GE(conn_spy.count(), 1);
    EXPECT_EQ(err_spy.count(), 0);
    EXPECT_TRUE(server.estimatedClockOffsetMs().has_value());

    const auto all_detections = store.allDetections();
    EXPECT_EQ(all_detections.size(), 3);
    QSet<QString> seen_sha256;
    bool saw_gcs_projected = false;
    bool saw_pi5_geo = false;
    for (const auto& det : all_detections) {
        EXPECT_FALSE(det.image_path.isEmpty());
        EXPECT_TRUE(QFileInfo::exists(det.image_path));
        const QImage img(det.image_path);
        EXPECT_FALSE(img.isNull()) << "Failed to decode JPEG: " << det.image_path.toStdString();
        EXPECT_GT(img.width(), 0);
        EXPECT_GT(img.height(), 0);
        EXPECT_EQ(det.payload_sha256.size(), 64);
        seen_sha256.insert(det.payload_sha256);
        if (det.geo_source == QStringLiteral("gcs_projected")) {
            saw_gcs_projected = true;
        } else if (det.geo_source == QStringLiteral("pi5")) {
            saw_pi5_geo = true;
        }
    }
    EXPECT_EQ(seen_sha256.size(), all_detections.size());
    EXPECT_TRUE(saw_gcs_projected);
    EXPECT_TRUE(saw_pi5_geo);

    server.stop();
    store.close();
}

} // namespace
