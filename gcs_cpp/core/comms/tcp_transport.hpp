#pragma once

#include <QTcpSocket>

#include "core/comms/transport.hpp"

namespace sar::gcs {

class TcpTransport final : public IMavlinkTransport {
    Q_OBJECT

public:
    explicit TcpTransport(QObject* parent = nullptr);
    ~TcpTransport() override;

    bool open(const TransportConfig& cfg) override;
    void close() override;
    bool sendBytes(const QByteArray& data) override;
    [[nodiscard]] bool isOpen() const override;
    [[nodiscard]] QString description() const override;

private slots:
    void onConnected();
    void onDisconnected();
    void onReadyRead();

private:
    QTcpSocket* socket_{nullptr};
    QString host_;
    quint16 remote_port_{0};
    bool connected_{false};
};

} // namespace sar::gcs
