#include "core/sar/sar_bridge_server.hpp"

#include <algorithm>
#include <string>
#include <utility>

#include <QAbstractSocket>
#include <QByteArray>
#include <QCryptographicHash>
#include <QDateTime>
#include <QMetaType>
#include <QUuid>

#include "sar_protocol/messages.hpp"

namespace sar::gcs {

namespace {

[[nodiscard]] QString qStringFromView(std::string_view sv) {
    return QString::fromUtf8(sv.data(), static_cast<qsizetype>(sv.size()));
}

} // namespace

SarBridgeServer::SarBridgeServer(SarDetectionStore* store, QObject* parent)
    : QObject(parent)
    , store_(store)
    , server_(this) {
    qRegisterMetaType<sar::gcs::SarIngestionResult>("SarIngestionResult");
    qRegisterMetaType<sar::gcs::SarIngestionResult>("sar::gcs::SarIngestionResult");
    qRegisterMetaType<sar::msg::PiHealth>("sar::msg::PiHealth");

    connect(&server_, &QTcpServer::newConnection, this, &SarBridgeServer::onNewConnection);
}

SarBridgeServer::~SarBridgeServer() {
    stop();
}

bool SarBridgeServer::start(const QHostAddress& bind_addr, quint16 port, QString* error_out) {
    if (error_out != nullptr) {
        error_out->clear();
    }
    stop();

    if (!server_.listen(bind_addr, port)) {
        if (error_out != nullptr) {
            *error_out = server_.errorString();
        }
        return false;
    }
    return true;
}

void SarBridgeServer::stop() {
    if (server_.isListening()) {
        server_.close();
    }
    const bool had_client = (client_ != nullptr);
    detachCurrentClient(/*abort_socket=*/true, /*emit_disconnected=*/had_client);
    failAllPendingCommands(QStringLiteral("Bağlantı kesildi"));
}

bool SarBridgeServer::isListening() const noexcept {
    return server_.isListening();
}

quint16 SarBridgeServer::serverPort() const noexcept {
    return server_.serverPort();
}

bool SarBridgeServer::hasClient() const noexcept {
    return client_ != nullptr && client_->state() == QAbstractSocket::ConnectedState;
}

QString SarBridgeServer::peerAddressString() const {
    if (!hasClient()) {
        return QString();
    }
    const QHostAddress addr = client_->peerAddress();
    if (addr.isNull()) {
        return QString();
    }
    return QStringLiteral("%1:%2").arg(addr.toString()).arg(client_->peerPort());
}

void SarBridgeServer::setSessionIdProvider(std::function<qint64()> provider) {
    session_id_provider_ = std::move(provider);
}

void SarBridgeServer::setClockOffsetSyncEnabled(bool enabled) noexcept {
    clock_offset_sync_enabled_ = enabled;
}

std::optional<qint64> SarBridgeServer::estimatedClockOffsetMs() const noexcept {
    return estimated_clock_offset_ms_;
}

void SarBridgeServer::setVisionCommandTimeoutMs(int timeout_ms) noexcept {
    command_timeout_ms_ = std::max(timeout_ms, 50);
}

QString SarBridgeServer::sendVisionCommand(sar::msg::VisionCmdAction action,
                                           const QString& params_json) {
    if (!hasClient()) {
        return QString();
    }

    const QString cmd_id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    const sar::msg::VisionCmd cmd{
        .cmd_id = cmd_id.toStdString(),
        .action = action,
        .params_json = params_json.toStdString(),
    };

    const auto json_res = sar::msg::serializeVisionCmd(cmd);
    if (!json_res.ok()) {
        return QString();
    }

    if (!sendEncodedFrame(sar::wire::MessageType::VisionCmd, *json_res.value)) {
        return QString();
    }

    auto* timer = new QTimer(this);
    timer->setSingleShot(true);
    timer->setTimerType(Qt::PreciseTimer);
    connect(timer, &QTimer::timeout, this, [this, cmd_id]() {
        const auto it = pending_commands_.find(cmd_id);
        if (it == pending_commands_.end()) {
            return;
        }
        QTimer* expired = it.value();
        pending_commands_.erase(it);
        if (expired != nullptr) {
            expired->deleteLater();
        }
        emit visionCommandAcked(cmd_id, false, QStringLiteral("Zaman aşımı"));
    });

    pending_commands_.insert(cmd_id, timer);
    timer->start(command_timeout_ms_);
    return cmd_id;
}

void SarBridgeServer::onNewConnection() {
    while (server_.hasPendingConnections()) {
        QTcpSocket* next = server_.nextPendingConnection();
        if (next == nullptr) {
            continue;
        }

        if (client_ != nullptr) {
            detachCurrentClient(/*abort_socket=*/true, /*emit_disconnected=*/true);
        }
        failAllPendingCommands(QStringLiteral("Bağlantı kesildi"));

        client_ = next;
        client_->setParent(this);
        client_->setSocketOption(QAbstractSocket::LowDelayOption, 1);
        decoder_.reset();

        connect(client_, &QTcpSocket::readyRead, this, &SarBridgeServer::onClientReadyRead);
        connect(client_, &QTcpSocket::disconnected, this, &SarBridgeServer::onClientDisconnected);

        const QPointer<QTcpSocket> attached(client_);
        emit clientConnected(peerAddressString());
        if (!attached.isNull() && attached == client_ && attached->bytesAvailable() > 0) {
            onClientReadyRead();
        }
    }
}

void SarBridgeServer::onClientReadyRead() {
    if (client_ == nullptr) {
        return;
    }

    const QPointer<QTcpSocket> active_socket(client_);
    const QByteArray chunk = active_socket->readAll();
    if (chunk.isEmpty()) {
        return;
    }

    const auto frames_res = decoder_.feed(std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t*>(chunk.constData()),
        static_cast<std::size_t>(chunk.size())));

    if (!frames_res.ok()) {
        reportProtocolError(frames_res.error, /*send_error_frame=*/true);
        if (!active_socket.isNull()) {
            active_socket->flush();
        }
        decoder_.reset();

        if (!active_socket.isNull() && active_socket == client_) {
            disconnect(active_socket, &QTcpSocket::readyRead,
                       this, &SarBridgeServer::onClientReadyRead);
            active_socket->disconnectFromHost();
        }
        return;
    }

    for (const sar::wire::RawFrame& frame : *frames_res.value) {
        if (active_socket.isNull() || active_socket != client_) {
            break;
        }
        handleDecodedFrame(frame);
    }
}

void SarBridgeServer::onClientDisconnected() {
    auto* sender_sock = qobject_cast<QTcpSocket*>(sender());
    if (sender_sock != nullptr && sender_sock != client_) {
        sender_sock->deleteLater();
        return;
    }
    detachCurrentClient(/*abort_socket=*/false, /*emit_disconnected=*/true);
    failAllPendingCommands(QStringLiteral("Bağlantı kesildi"));
}

void SarBridgeServer::handleDecodedFrame(const sar::wire::RawFrame& frame) {
    switch (frame.msg_type) {
        case sar::wire::MessageType::TimeSyncReq:
            handleTimeSyncReq(frame);
            break;
        case sar::wire::MessageType::DetectionEvent:
            handleDetectionEvent(frame);
            break;
        case sar::wire::MessageType::PiHealth:
            handlePiHealth(frame);
            break;
        case sar::wire::MessageType::VisionCmdAck:
            handleVisionCmdAck(frame);
            break;
        case sar::wire::MessageType::ErrorFrame:
            handleErrorFrame(frame);
            break;
        case sar::wire::MessageType::TimeSyncResp:
        case sar::wire::MessageType::DetectionAck:
        case sar::wire::MessageType::VisionCmd: {
            const std::string_view code_sv = "UNEXPECTED_MESSAGE_TYPE";
            const std::string_view msg_sv = "Unexpected server-side message type received";
            sendErrorFrame(code_sv, msg_sv);
            emit protocolError(qStringFromView(code_sv), qStringFromView(msg_sv));
            break;
        }
    }
}

void SarBridgeServer::handleTimeSyncReq(const sar::wire::RawFrame& frame) {
    const auto req_res = sar::msg::deserializeTimeSyncReq(frame.header_json);
    if (!req_res.ok()) {
        reportProtocolError(req_res.error, /*send_error_frame=*/true);
        return;
    }

    const qint64 t2 = QDateTime::currentMSecsSinceEpoch();
    const qint64 offset_ms = t2 - req_res.value->t1_client_tx_ms;
    estimated_clock_offset_ms_ = offset_ms;
    if (clock_offset_sync_enabled_ && !store_.isNull()) {
        store_->setClockOffsetMs(offset_ms);
    }

    const qint64 t3 = std::max(t2, QDateTime::currentMSecsSinceEpoch());
    const sar::msg::TimeSyncResp resp{
        .seq = req_res.value->seq,
        .t1_client_tx_ms = req_res.value->t1_client_tx_ms,
        .t2_server_rx_ms = t2,
        .t3_server_tx_ms = t3,
    };

    const auto json_res = sar::msg::serializeTimeSyncResp(resp);
    if (!json_res.ok()) {
        reportProtocolError(json_res.error, /*send_error_frame=*/true);
        return;
    }
    (void)sendEncodedFrame(sar::wire::MessageType::TimeSyncResp, *json_res.value);
}

void SarBridgeServer::handleDetectionEvent(const sar::wire::RawFrame& frame) {
    const auto ev_res =
        sar::msg::deserializeDetectionEvent(frame.header_json, frame.payload.size());
    if (!ev_res.ok()) {
        reportProtocolError(ev_res.error, /*send_error_frame=*/true);
        return;
    }

    const sar::msg::DetectionEvent& ev = *ev_res.value;
    const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
    const QByteArray jpeg =
        frame.payload.empty()
            ? QByteArray()
            : QByteArray(reinterpret_cast<const char*>(frame.payload.data()),
                         static_cast<qsizetype>(frame.payload.size()));

    if (!ev.payload_sha256.empty()) {
        const QByteArray actual_sha =
            QCryptographicHash::hash(jpeg, QCryptographicHash::Sha256).toHex();
        const QByteArray expected_sha =
            QByteArray::fromStdString(ev.payload_sha256).trimmed().toLower();
        if (actual_sha != expected_sha) {
            sar::msg::DetectionAck ack{};
            ack.event_uuid = ev.event_uuid;
            ack.status = sar::msg::DetectionAckStatus::Rejected;
            ack.gcs_rx_ms = now_ms;
            ack.error_code = "PAYLOAD_SHA256_MISMATCH";
            ack.message = "Payload SHA-256 verification failed";
            sendDetectionAck(ack);
            emit protocolError(QStringLiteral("PAYLOAD_SHA256_MISMATCH"),
                               QString::fromStdString(ack.message));
            return;
        }
    }

    if (store_.isNull() || !store_->isOpen()) {
        sar::msg::DetectionAck ack{};
        ack.event_uuid = ev.event_uuid;
        ack.status = sar::msg::DetectionAckStatus::Rejected;
        ack.gcs_rx_ms = now_ms;
        ack.error_code = "STORE_UNAVAILABLE";
        ack.message = "Detection store is unavailable";
        sendDetectionAck(ack);
        return;
    }

    const qint64 session_id = session_id_provider_ ? session_id_provider_() : 0;
    const SarIngestionResult result = store_->ingestDetection(ev, jpeg, now_ms, session_id);
    sendDetectionAck(result.ack);
    emit detectionIngested(QString::fromStdString(ev.event_uuid), result);
}

void SarBridgeServer::handlePiHealth(const sar::wire::RawFrame& frame) {
    const auto res = sar::msg::deserializePiHealth(frame.header_json);
    if (!res.ok()) {
        reportProtocolError(res.error, /*send_error_frame=*/true);
        return;
    }

    if (!store_.isNull() && store_->isOpen()) {
        store_->logPiHealth(*res.value, QDateTime::currentMSecsSinceEpoch());
    }
    emit piHealthReceived(*res.value);
}

void SarBridgeServer::handleVisionCmdAck(const sar::wire::RawFrame& frame) {
    const auto res = sar::msg::deserializeVisionCmdAck(frame.header_json);
    if (!res.ok()) {
        reportProtocolError(res.error, /*send_error_frame=*/true);
        return;
    }

    const QString cmd_id = QString::fromStdString(res.value->cmd_id);
    const auto it = pending_commands_.find(cmd_id);
    if (it == pending_commands_.end()) {
        return;
    }

    QTimer* timer = it.value();
    pending_commands_.erase(it);
    if (timer != nullptr) {
        timer->stop();
        timer->disconnect(this);
        timer->deleteLater();
    }

    emit visionCommandAcked(cmd_id, res.value->accepted,
                            QString::fromStdString(res.value->message));
}

void SarBridgeServer::handleErrorFrame(const sar::wire::RawFrame& frame) {
    const auto res = sar::msg::deserializeErrorFrame(frame.header_json);
    if (!res.ok()) {
        reportProtocolError(res.error, /*send_error_frame=*/false);
        return;
    }
    emit protocolError(QString::fromStdString(res.value->code),
                       QString::fromStdString(res.value->message));
}

bool SarBridgeServer::sendEncodedFrame(sar::wire::MessageType type,
                                       std::string_view header_json,
                                       std::span<const std::uint8_t> payload) {
    if (!hasClient()) {
        return false;
    }

    const auto encoded = sar::wire::encodeFrame(type, header_json, payload);
    if (!encoded.ok()) {
        return false;
    }

    const qint64 byte_count = static_cast<qint64>(encoded.value->size());
    const qint64 written =
        client_->write(reinterpret_cast<const char*>(encoded.value->data()), byte_count);
    if (written != byte_count) {
        return false;
    }
    client_->flush();
    return true;
}

void SarBridgeServer::sendErrorFrame(std::string_view code,
                                     std::string_view message,
                                     std::string_view ref_id) {
    const sar::msg::ErrorFrame ef{
        .code = std::string(code),
        .message = std::string(message),
        .ref_id = std::string(ref_id),
    };
    const auto json_res = sar::msg::serializeErrorFrame(ef);
    if (json_res.ok()) {
        (void)sendEncodedFrame(sar::wire::MessageType::ErrorFrame, *json_res.value);
    }
}

void SarBridgeServer::sendDetectionAck(const sar::msg::DetectionAck& ack) {
    const auto json_res = sar::msg::serializeDetectionAck(ack);
    if (json_res.ok()) {
        (void)sendEncodedFrame(sar::wire::MessageType::DetectionAck, *json_res.value);
    }
}

void SarBridgeServer::reportProtocolError(const sar::ProtocolError& err,
                                          bool send_error_frame,
                                          std::string_view ref_id) {
    const std::string_view code_sv = sar::errorCodeToString(err.code);
    if (send_error_frame) {
        sendErrorFrame(code_sv, err.message, ref_id);
    }
    emit protocolError(qStringFromView(code_sv), QString::fromStdString(err.message));
}

void SarBridgeServer::failAllPendingCommands(const QString& reason) {
    if (pending_commands_.isEmpty()) {
        return;
    }

    QHash<QString, QTimer*> to_fail;
    to_fail.swap(pending_commands_);

    for (auto it = to_fail.begin(); it != to_fail.end(); ++it) {
        if (QTimer* timer = it.value(); timer != nullptr) {
            timer->stop();
            timer->disconnect(this);
            timer->deleteLater();
        }
        emit visionCommandAcked(it.key(), false, reason);
    }
}

void SarBridgeServer::detachCurrentClient(bool abort_socket, bool emit_disconnected) {
    if (client_ == nullptr) {
        decoder_.reset();
        return;
    }

    QTcpSocket* old = client_;
    client_ = nullptr;
    decoder_.reset();

    old->disconnect(this);
    if (abort_socket && old->state() != QAbstractSocket::UnconnectedState) {
        old->abort();
    }
    old->deleteLater();

    if (emit_disconnected) {
        emit clientDisconnected();
    }
}

} // namespace sar::gcs
