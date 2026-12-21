#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string_view>

#include <QHash>
#include <QHostAddress>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>

#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "sar_protocol/error.hpp"
#include "sar_protocol/framing.hpp"
#include "sar_protocol/types.hpp"

namespace sar::gcs {

/// TCP SAR1 server (:14560 default) handling single-client Pi 5 connections,
/// TIME_SYNC clock estimation, PI_HEALTH logging, SHA-256 verified DETECTION_EVENT
/// ingestion, and VISION_CMD request/ACK tracking.
class SarBridgeServer final : public QObject {
    Q_OBJECT

public:
    explicit SarBridgeServer(SarDetectionStore* store, QObject* parent = nullptr);
    ~SarBridgeServer() override;

    [[nodiscard]] bool start(const QHostAddress& bind_addr = QHostAddress::AnyIPv4,
                             quint16 port = 14560,
                             QString* error_out = nullptr);
    void stop();

    [[nodiscard]] bool isListening() const noexcept;
    [[nodiscard]] quint16 serverPort() const noexcept;
    [[nodiscard]] bool hasClient() const noexcept;
    [[nodiscard]] QString peerAddressString() const;

    void setSessionIdProvider(std::function<qint64()> provider);
    void setClockOffsetSyncEnabled(bool enabled) noexcept;
    [[nodiscard]] std::optional<qint64> estimatedClockOffsetMs() const noexcept;
    void setVisionCommandTimeoutMs(int timeout_ms) noexcept;

    [[nodiscard]] QString sendVisionCommand(
        sar::msg::VisionCmdAction action,
        const QString& params_json = QStringLiteral("{}"));

signals:
    void clientConnected(const QString& peer_address);
    void clientDisconnected();
    void piHealthReceived(const sar::msg::PiHealth& health);
    void detectionIngested(const QString& event_uuid, const sar::gcs::SarIngestionResult& result);
    void visionCommandAcked(const QString& cmd_id, bool accepted, const QString& message);
    void protocolError(const QString& code, const QString& message);

private slots:
    void onNewConnection();
    void onClientReadyRead();
    void onClientDisconnected();

private:
    void handleDecodedFrame(const sar::wire::RawFrame& frame);
    void handleTimeSyncReq(const sar::wire::RawFrame& frame);
    void handleDetectionEvent(const sar::wire::RawFrame& frame);
    void handlePiHealth(const sar::wire::RawFrame& frame);
    void handleVisionCmdAck(const sar::wire::RawFrame& frame);
    void handleErrorFrame(const sar::wire::RawFrame& frame);

    [[nodiscard]] bool sendEncodedFrame(sar::wire::MessageType type,
                                        std::string_view header_json,
                                        std::span<const std::uint8_t> payload = {});
    void sendErrorFrame(std::string_view code,
                        std::string_view message,
                        std::string_view ref_id = {});
    void sendDetectionAck(const sar::msg::DetectionAck& ack);
    void reportProtocolError(const sar::ProtocolError& err,
                             bool send_error_frame,
                             std::string_view ref_id = {});

    void failAllPendingCommands(const QString& reason);
    void detachCurrentClient(bool abort_socket, bool emit_disconnected);

    QPointer<SarDetectionStore> store_;
    QTcpServer server_;
    QTcpSocket* client_{nullptr};
    sar::wire::FrameDecoder decoder_;

    std::function<qint64()> session_id_provider_;
    bool clock_offset_sync_enabled_{true};
    std::optional<qint64> estimated_clock_offset_ms_;
    int command_timeout_ms_{5000};
    QHash<QString, QTimer*> pending_commands_;
};

} // namespace sar::gcs
