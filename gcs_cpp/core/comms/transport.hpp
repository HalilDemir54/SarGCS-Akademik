#pragma once

#include <cstdint>

#include <QByteArray>
#include <QObject>
#include <QString>

namespace sar::gcs {

enum class TransportType : std::uint8_t {
    Udp = 0,
    Serial = 1,
    Tcp = 2
};

struct TransportConfig {
    TransportType type{TransportType::Udp};
    QString host{QStringLiteral("0.0.0.0")};
    quint16 local_port{14550};
    quint16 remote_port{14550};
    QString serial_port_name;
    qint32 baud_rate{115200};
};

class IMavlinkTransport : public QObject {
    Q_OBJECT

public:
    explicit IMavlinkTransport(QObject* parent = nullptr) : QObject(parent) {}
    ~IMavlinkTransport() override = default;

    virtual bool open(const TransportConfig& cfg) = 0;
    virtual void close() = 0;
    virtual bool sendBytes(const QByteArray& data) = 0;
    [[nodiscard]] virtual bool isOpen() const = 0;
    [[nodiscard]] virtual QString description() const = 0;

signals:
    void bytesReceived(const QByteArray& data);
    void connectionStateChanged(bool connected, const QString& detail);
    void errorOccurred(const QString& message);
};

} // namespace sar::gcs
