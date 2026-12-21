#include "core/comms/udp_transport.hpp"

#include <QAbstractSocket>

namespace sar::gcs {

namespace {

QHostAddress normalizeSenderAddress(const QHostAddress& address) {
    if (address.protocol() == QAbstractSocket::IPv6Protocol) {
        bool ok = false;
        const quint32 ipv4 = address.toIPv4Address(&ok);
        if (ok) {
            return QHostAddress(ipv4);
        }
    }
    return address;
}

} // namespace

UdpTransport::UdpTransport(QObject* parent)
    : IMavlinkTransport(parent)
    , socket_(new QUdpSocket(this)) {
    connect(socket_, &QUdpSocket::readyRead, this, &UdpTransport::onReadyRead);
    connect(socket_, &QUdpSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) {
        if (!suppress_socket_error_ && socket_ != nullptr) {
            emit errorOccurred(socket_->errorString());
        }
    });
}

UdpTransport::~UdpTransport() {
    if (socket_ != nullptr && socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->blockSignals(true);
        socket_->close();
    }
}

bool UdpTransport::open(const TransportConfig& cfg) {
    close();

    if (cfg.type != TransportType::Udp) {
        emit errorOccurred(QStringLiteral("Invalid transport type for UdpTransport"));
        return false;
    }

    const QString host = cfg.host.trimmed();
    QHostAddress preset_peer;
    quint16 preset_port = 0;

    if (!host.isEmpty() && host != QStringLiteral("0.0.0.0")) {
        if (host.compare(QStringLiteral("localhost"), Qt::CaseInsensitive) == 0) {
            preset_peer = QHostAddress(QHostAddress::LocalHost);
        } else {
            preset_peer = QHostAddress(host);
        }
        if (preset_peer.isNull()) {
            emit errorOccurred(QStringLiteral("Invalid UDP peer host address: %1").arg(host));
            return false;
        }
        preset_port = cfg.remote_port;
    }

    suppress_socket_error_ = true;
    const bool bound = socket_->bind(QHostAddress::AnyIPv4, cfg.local_port);
    const QString bind_error = bound ? QString{} : socket_->errorString();
    suppress_socket_error_ = false;

    if (!bound) {
        emit errorOccurred(bind_error);
        return false;
    }

    peer_address_ = preset_peer;
    peer_port_ = preset_port;
    emit connectionStateChanged(true, description());
    return true;
}

void UdpTransport::close() {
    if (socket_ == nullptr) {
        return;
    }

    const bool was_open = isOpen();
    if (socket_->state() != QAbstractSocket::UnconnectedState) {
        socket_->close();
    }
    peer_address_.clear();
    peer_port_ = 0;

    if (was_open) {
        emit connectionStateChanged(false, QStringLiteral("UDP closed"));
    }
}

bool UdpTransport::sendBytes(const QByteArray& data) {
    if (!isOpen() || peer_address_.isNull() || peer_port_ == 0) {
        return false;
    }

    const qint64 written = socket_->writeDatagram(data, peer_address_, peer_port_);
    if (written < 0 || written != data.size()) {
        emit errorOccurred(socket_->errorString());
        return false;
    }
    return true;
}

bool UdpTransport::isOpen() const {
    return socket_ != nullptr && socket_->state() == QAbstractSocket::BoundState;
}

QString UdpTransport::description() const {
    if (!isOpen()) {
        return QStringLiteral("UDP (closed)");
    }
    if (!peer_address_.isNull() && peer_port_ != 0) {
        return QStringLiteral("UDP :%1 -> %2:%3")
            .arg(boundPort())
            .arg(peer_address_.toString())
            .arg(peer_port_);
    }
    return QStringLiteral("UDP :%1").arg(boundPort());
}

quint16 UdpTransport::boundPort() const noexcept {
    return isOpen() ? socket_->localPort() : 0;
}

QString UdpTransport::learnedPeerHost() const {
    return peer_address_.isNull() ? QString{} : peer_address_.toString();
}

quint16 UdpTransport::learnedPeerPort() const noexcept {
    return peer_port_;
}

void UdpTransport::onReadyRead() {
    while (socket_ != nullptr && socket_->hasPendingDatagrams()) {
        const qint64 pending_size = socket_->pendingDatagramSize();
        if (pending_size < 0) {
            break;
        }

        QByteArray buffer;
        buffer.resize(static_cast<qsizetype>(pending_size));

        QHostAddress sender;
        quint16 sender_port = 0;
        const qint64 read_len = socket_->readDatagram(buffer.data(), pending_size, &sender, &sender_port);
        if (read_len < 0) {
            emit errorOccurred(socket_->errorString());
            break;
        }

        buffer.resize(static_cast<qsizetype>(read_len));
        if (!sender.isNull() && sender_port != 0) {
            peer_address_ = normalizeSenderAddress(sender);
            peer_port_ = sender_port;
        }
        emit bytesReceived(buffer);
    }
}

} // namespace sar::gcs
