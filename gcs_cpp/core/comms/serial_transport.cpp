#include "core/comms/serial_transport.hpp"

#include <QIODevice>
#include <QMetaObject>
#include <QSerialPortInfo>

namespace sar::gcs {

SerialTransport::SerialTransport(QObject* parent)
    : IMavlinkTransport(parent)
    , serial_(new QSerialPort(this)) {
    connect(serial_, &QSerialPort::readyRead, this, &SerialTransport::onReadyRead);
    connect(serial_, &QSerialPort::errorOccurred, this, [this](QSerialPort::SerialPortError err) {
        if (suppress_port_error_ || err == QSerialPort::NoError || serial_ == nullptr) {
            return;
        }
        emit errorOccurred(serial_->errorString());
        if (err == QSerialPort::ResourceError && serial_->isOpen()) {
            QMetaObject::invokeMethod(this, &SerialTransport::close, Qt::QueuedConnection);
        }
    });
}

SerialTransport::~SerialTransport() {
    if (serial_ != nullptr && serial_->isOpen()) {
        serial_->blockSignals(true);
        serial_->close();
    }
}

QList<SerialPortInfo> SerialTransport::availablePorts() {
    QList<SerialPortInfo> result;
    const QList<QSerialPortInfo> ports = QSerialPortInfo::availablePorts();
    result.reserve(ports.size());
    for (const QSerialPortInfo& info : ports) {
        SerialPortInfo entry;
        entry.port_name = info.portName();
        entry.description = info.description();
        entry.vendor_id = info.hasVendorIdentifier() ? info.vendorIdentifier() : 0;
        entry.product_id = info.hasProductIdentifier() ? info.productIdentifier() : 0;
        result.push_back(entry);
    }
    return result;
}

bool SerialTransport::open(const TransportConfig& cfg) {
    close();

    if (cfg.type != TransportType::Serial) {
        emit errorOccurred(QStringLiteral("Invalid transport type for SerialTransport"));
        return false;
    }

    const QString port_name = cfg.serial_port_name.trimmed();
    if (port_name.isEmpty()) {
        emit errorOccurred(QStringLiteral("Serial port name cannot be empty"));
        return false;
    }

    if (cfg.baud_rate <= 0) {
        emit errorOccurred(QStringLiteral("Invalid serial baud rate: %1").arg(cfg.baud_rate));
        return false;
    }

    suppress_port_error_ = true;
    serial_->setPortName(port_name);
    const bool baud_ok = serial_->setBaudRate(cfg.baud_rate);
    const bool config_ok = baud_ok
        && serial_->setDataBits(QSerialPort::Data8)
        && serial_->setParity(QSerialPort::NoParity)
        && serial_->setStopBits(QSerialPort::OneStop)
        && serial_->setFlowControl(QSerialPort::NoFlowControl);

    const bool opened = config_ok && serial_->open(QIODevice::ReadWrite);
    const QString err = opened ? QString{} : serial_->errorString();
    suppress_port_error_ = false;

    if (!opened) {
        emit errorOccurred(err.isEmpty() ? QStringLiteral("Failed to open serial port") : err);
        return false;
    }

    port_name_ = port_name;
    baud_rate_ = cfg.baud_rate;
    emit connectionStateChanged(true, description());
    return true;
}

void SerialTransport::close() {
    if (serial_ == nullptr) {
        return;
    }

    const bool was_open = serial_->isOpen();
    if (was_open) {
        serial_->close();
    }
    port_name_.clear();
    baud_rate_ = 115200;

    if (was_open) {
        emit connectionStateChanged(false, QStringLiteral("Serial closed"));
    }
}

bool SerialTransport::sendBytes(const QByteArray& data) {
    if (!isOpen()) {
        return false;
    }

    const qint64 written = serial_->write(data);
    if (written < 0 || written != data.size()) {
        emit errorOccurred(serial_->errorString());
        return false;
    }
    return true;
}

bool SerialTransport::isOpen() const {
    return serial_ != nullptr && serial_->isOpen();
}

QString SerialTransport::description() const {
    if (!isOpen()) {
        return QStringLiteral("Serial (closed)");
    }
    return QStringLiteral("Serial %1 @ %2").arg(port_name_).arg(baud_rate_);
}

void SerialTransport::onReadyRead() {
    if (serial_ == nullptr) {
        return;
    }

    const QByteArray data = serial_->readAll();
    if (!data.isEmpty()) {
        emit bytesReceived(data);
    }
}

} // namespace sar::gcs
