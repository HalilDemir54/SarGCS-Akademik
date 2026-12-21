#pragma once

#include <QHostAddress>
#include <QUdpSocket>

#include "core/comms/transport.hpp"

namespace sar::gcs {

class UdpTransport final : public IMavlinkTransport {
    Q_OBJECT

public:
    explicit UdpTransport(QObject* parent = nullptr);
    ~UdpTransport() override;

    bool open(const TransportConfig& cfg) override;
    void close() override;
    bool sendBytes(const QByteArray& data) override;
    [[nodiscard]] bool isOpen() const override;
    [[nodiscard]] QString description() const override;

    [[nodiscard]] quint16 boundPort() const noexcept;
    [[nodiscard]] QString learnedPeerHost() const;
    [[nodiscard]] quint16 learnedPeerPort() const noexcept;

private slots:
    void onReadyRead();

private:
    QUdpSocket* socket_{nullptr};
    QHostAddress peer_address_;
    quint16 peer_port_{0};
    bool suppress_socket_error_{false};
};

} // namespace sar::gcs
