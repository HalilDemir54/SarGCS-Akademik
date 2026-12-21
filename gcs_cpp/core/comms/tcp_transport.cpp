#include "core/comms/tcp_transport.hpp"

#include <QAbstractSocket>

namespace sar::gcs {

TcpTransport::TcpTransport(QObject* parent)
    : IMavlinkTransport(parent)
    , socket_(new QTcpSocket(this)) {
    connect(socket_, &QTcpSocket::connected, this, &TcpTransport::onConnected);
    connect(socket_, &QTcpSocket::disconnected, this, &TcpTransport::onDisconnected);
    connect(socket_, &QTcpSocket::readyRead, this, &TcpTransport::onReadyRead);
    connect(socket_, &QTcpSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) {
        if (socket_ != nullptr) {
            emit errorOccurred(socket_->errorString());
        }
    });
}

TcpTransport::~TcpTransport() {
    if (socket_ != nullptr && socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->blockSignals(true);
        socket_->abort();
    }
}

bool TcpTransport::open(const TransportConfig& cfg) {
    close();

    if (cfg.type != TransportType::Tcp) {
        emit errorOccurred(QStringLiteral("Invalid transport type for TcpTransport"));
        return false;
    }

    const QString host = cfg.host.trimmed();
    if (host.isEmpty() || cfg.remote_port == 0) {
        emit errorOccurred(QStringLiteral("Invalid TCP host or remote port"));
        return false;
    }

    host_ = host;
    remote_port_ = cfg.remote_port;
    connected_ = false;
    socket_->connectToHost(host_, remote_port_);
    return true;
}

void TcpTransport::close() {
    if (socket_ == nullptr) {
        return;
    }

    const bool was_connected = connected_;
    if (socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->abort();
    }

    host_.clear();
    remote_port_ = 0;

    if (was_connected && connected_) {
        connected_ = false;
        emit connectionStateChanged(false, QStringLiteral("TCP closed"));
    }
}

bool TcpTransport::sendBytes(const QByteArray& data) {
    if (!isOpen()) {
        return false;
    }

    const qint64 written = socket_->write(data);
    if (written < 0 || written != data.size()) {
        emit errorOccurred(socket_->errorString());
        return false;
    }
    return true;
}

bool TcpTransport::isOpen() const {
    return socket_ != nullptr && socket_->state() == QAbstractSocket::ConnectedState;
}

QString TcpTransport::description() const {
    if (host_.isEmpty() || remote_port_ == 0) {
        return QStringLiteral("TCP (closed)");
    }
    if (isOpen()) {
        return QStringLiteral("TCP %1:%2").arg(host_).arg(remote_port_);
    }
    return QStringLiteral("TCP %1:%2 (disconnected)").arg(host_).arg(remote_port_);
}

void TcpTransport::onConnected() {
    connected_ = true;
    if (socket_ != nullptr) {
        socket_->setSocketOption(QAbstractSocket::LowDelayOption, 1);
    }
    emit connectionStateChanged(true, description());
}

void TcpTransport::onDisconnected() {
    if (connected_) {
        connected_ = false;
        emit connectionStateChanged(false, QStringLiteral("TCP disconnected"));
    }
}

void TcpTransport::onReadyRead() {
    if (socket_ == nullptr) {
        return;
    }

    const QByteArray data = socket_->readAll();
    if (!data.isEmpty()) {
        emit bytesReceived(data);
    }
}

} // namespace sar::gcs
