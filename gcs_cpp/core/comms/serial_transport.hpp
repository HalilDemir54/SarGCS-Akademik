#pragma once

#include <QList>
#include <QSerialPort>

#include "core/comms/transport.hpp"

namespace sar::gcs {

struct SerialPortInfo {
    QString port_name;
    QString description;
    quint16 vendor_id{0};
    quint16 product_id{0};
};

class SerialTransport final : public IMavlinkTransport {
    Q_OBJECT

public:
    explicit SerialTransport(QObject* parent = nullptr);
    ~SerialTransport() override;

    [[nodiscard]] static QList<SerialPortInfo> availablePorts();

    bool open(const TransportConfig& cfg) override;
    void close() override;
    bool sendBytes(const QByteArray& data) override;
    [[nodiscard]] bool isOpen() const override;
    [[nodiscard]] QString description() const override;

private slots:
    void onReadyRead();

private:
    QSerialPort* serial_{nullptr};
    QString port_name_;
    qint32 baud_rate_{115200};
    bool suppress_port_error_{false};
};

} // namespace sar::gcs
