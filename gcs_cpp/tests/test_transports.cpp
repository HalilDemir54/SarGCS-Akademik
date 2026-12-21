#include <QByteArray>
#include <QCoreApplication>
#include <QHostAddress>
#include <QSerialPort>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTest>
#include <QUdpSocket>

#include <gtest/gtest.h>

#include "core/comms/serial_transport.hpp"
#include "core/comms/tcp_transport.hpp"
#include "core/comms/udp_transport.hpp"

namespace {

using sar::gcs::IMavlinkTransport;
using sar::gcs::SerialPortInfo;
using sar::gcs::SerialTransport;
using sar::gcs::TcpTransport;
using sar::gcs::TransportConfig;
using sar::gcs::TransportType;
using sar::gcs::UdpTransport;

TEST(UdpTransport, LearnsPeerOnFirstDatagramAndReplies) {
    UdpTransport udp;

    TransportConfig cfg;
    cfg.type = TransportType::Udp;
    cfg.host = QStringLiteral("0.0.0.0");
    cfg.local_port = 0;

    ASSERT_TRUE(udp.open(cfg));
    EXPECT_TRUE(udp.isOpen());
    EXPECT_NE(udp.boundPort(), 0U);
    EXPECT_TRUE(udp.learnedPeerHost().isEmpty());
    EXPECT_EQ(udp.learnedPeerPort(), 0U);

    // Before any peer is learned, sendBytes must fail cleanly.
    EXPECT_FALSE(udp.sendBytes(QByteArrayLiteral("x")));

    QUdpSocket sender;
    ASSERT_TRUE(sender.bind(QHostAddress::LocalHost, 0));
    const quint16 sender_port = sender.localPort();
    ASSERT_NE(sender_port, 0U);

    QSignalSpy rx_spy(&udp, &IMavlinkTransport::bytesReceived);
    ASSERT_TRUE(rx_spy.isValid());

    const QByteArray hello = QByteArrayLiteral("hello-mav");
    ASSERT_EQ(sender.writeDatagram(hello, QHostAddress::LocalHost, udp.boundPort()), hello.size());

    ASSERT_TRUE(QTest::qWaitFor([&]() { return rx_spy.count() >= 1; }, 2000));
    ASSERT_EQ(rx_spy.count(), 1);
    EXPECT_EQ(rx_spy.at(0).at(0).toByteArray(), hello);
    EXPECT_EQ(udp.learnedPeerHost(), QStringLiteral("127.0.0.1"));
    EXPECT_EQ(udp.learnedPeerPort(), sender_port);

    const QByteArray ack = QByteArrayLiteral("ack-mav");
    ASSERT_TRUE(udp.sendBytes(ack));

    ASSERT_TRUE(QTest::qWaitFor([&]() { return sender.hasPendingDatagrams(); }, 2000));
    QByteArray reply;
    reply.resize(static_cast<qsizetype>(sender.pendingDatagramSize()));
    const qint64 read_len = sender.readDatagram(reply.data(), reply.size());
    ASSERT_EQ(read_len, ack.size());
    EXPECT_EQ(reply, ack);

    udp.close();
    EXPECT_FALSE(udp.isOpen());
}

TEST(UdpTransport, RejectsWrongTransportTypeAndSupportsPresetPeer) {
    UdpTransport udp;
    QSignalSpy err_spy(&udp, &IMavlinkTransport::errorOccurred);

    TransportConfig wrong_cfg;
    wrong_cfg.type = TransportType::Tcp;
    EXPECT_FALSE(udp.open(wrong_cfg));
    EXPECT_FALSE(udp.isOpen());
    EXPECT_GE(err_spy.count(), 1);

    QUdpSocket peer;
    ASSERT_TRUE(peer.bind(QHostAddress::LocalHost, 0));

    TransportConfig preset_cfg;
    preset_cfg.type = TransportType::Udp;
    preset_cfg.host = QStringLiteral("127.0.0.1");
    preset_cfg.local_port = 0;
    preset_cfg.remote_port = peer.localPort();

    ASSERT_TRUE(udp.open(preset_cfg));
    EXPECT_EQ(udp.learnedPeerHost(), QStringLiteral("127.0.0.1"));
    EXPECT_EQ(udp.learnedPeerPort(), peer.localPort());

    const QByteArray msg = QByteArrayLiteral("preset-ping");
    ASSERT_TRUE(udp.sendBytes(msg));
    ASSERT_TRUE(QTest::qWaitFor([&]() { return peer.hasPendingDatagrams(); }, 2000));
    QByteArray received;
    received.resize(static_cast<qsizetype>(peer.pendingDatagramSize()));
    ASSERT_EQ(peer.readDatagram(received.data(), received.size()), msg.size());
    EXPECT_EQ(received, msg);
}

TEST(TcpTransport, ExchangesBytesWithLocalTcpServer) {
    QTcpServer server;
    ASSERT_TRUE(server.listen(QHostAddress::LocalHost, 0));

    QTcpSocket* server_client = nullptr;
    QObject::connect(&server, &QTcpServer::newConnection, &server, [&]() {
        server_client = server.nextPendingConnection();
    });

    TcpTransport tcp;
    QSignalSpy state_spy(&tcp, &IMavlinkTransport::connectionStateChanged);
    QSignalSpy rx_spy(&tcp, &IMavlinkTransport::bytesReceived);
    ASSERT_TRUE(state_spy.isValid());
    ASSERT_TRUE(rx_spy.isValid());

    TransportConfig cfg;
    cfg.type = TransportType::Tcp;
    cfg.host = QStringLiteral("127.0.0.1");
    cfg.remote_port = server.serverPort();

    ASSERT_TRUE(tcp.open(cfg));
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return tcp.isOpen() && server_client != nullptr;
    }, 2000));

    ASSERT_GE(state_spy.count(), 1);
    EXPECT_TRUE(state_spy.last().at(0).toBool());

    const QByteArray ping = QByteArrayLiteral("ping");
    ASSERT_TRUE(tcp.sendBytes(ping));
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return server_client->bytesAvailable() >= ping.size();
    }, 2000));
    EXPECT_EQ(server_client->readAll(), ping);

    const QByteArray pong = QByteArrayLiteral("pong");
    ASSERT_EQ(server_client->write(pong), pong.size());
    server_client->flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return rx_spy.count() >= 1; }, 2000));
    QByteArray collected;
    for (const auto& args : rx_spy) {
        collected.append(args.at(0).toByteArray());
    }
    EXPECT_EQ(collected, pong);

    tcp.close();
    EXPECT_FALSE(tcp.isOpen());
}

TEST(TcpTransport, RejectsInvalidHostOrPort) {
    TcpTransport tcp;
    QSignalSpy err_spy(&tcp, &IMavlinkTransport::errorOccurred);

    TransportConfig empty_host;
    empty_host.type = TransportType::Tcp;
    empty_host.host = QString();
    empty_host.remote_port = 5760;
    EXPECT_FALSE(tcp.open(empty_host));
    EXPECT_FALSE(tcp.isOpen());
    EXPECT_GE(err_spy.count(), 1);

    err_spy.clear();
    TransportConfig zero_port;
    zero_port.type = TransportType::Tcp;
    zero_port.host = QStringLiteral("127.0.0.1");
    zero_port.remote_port = 0;
    EXPECT_FALSE(tcp.open(zero_port));
    EXPECT_FALSE(tcp.isOpen());
    EXPECT_GE(err_spy.count(), 1);
}

TEST(SerialTransport, EnumeratesPortsSafelyAndRejectsMissingPort) {
    const QList<SerialPortInfo> ports = SerialTransport::availablePorts();
    (void)ports;

    SerialTransport serial;
    QSignalSpy err_spy(&serial, &IMavlinkTransport::errorOccurred);
    ASSERT_TRUE(err_spy.isValid());

    TransportConfig missing_cfg;
    missing_cfg.type = TransportType::Serial;
    missing_cfg.serial_port_name = QStringLiteral("SAR_NONEXISTENT_COM99");
    missing_cfg.baud_rate = 115200;

    EXPECT_FALSE(serial.open(missing_cfg));
    EXPECT_FALSE(serial.isOpen());
    EXPECT_GE(err_spy.count(), 1);

    err_spy.clear();
    TransportConfig empty_cfg;
    empty_cfg.type = TransportType::Serial;
    empty_cfg.serial_port_name = QString();
    empty_cfg.baud_rate = 115200;

    EXPECT_FALSE(serial.open(empty_cfg));
    EXPECT_FALSE(serial.isOpen());
    EXPECT_GE(err_spy.count(), 1);

    err_spy.clear();
    TransportConfig bad_baud_cfg;
    bad_baud_cfg.type = TransportType::Serial;
    bad_baud_cfg.serial_port_name = QStringLiteral("COM1");
    bad_baud_cfg.baud_rate = 0;

    EXPECT_FALSE(serial.open(bad_baud_cfg));
    EXPECT_FALSE(serial.isOpen());
    EXPECT_GE(err_spy.count(), 1);
}

TEST(SerialTransport, HandlesResourceErrorAndIdempotentCloseSafely) {
    SerialTransport serial;
    EXPECT_FALSE(serial.isOpen());
    EXPECT_EQ(serial.description(), QStringLiteral("Serial (closed)"));
    EXPECT_FALSE(serial.sendBytes(QByteArrayLiteral("hb")));

    auto* port = serial.findChild<QSerialPort*>();
    ASSERT_NE(port, nullptr);

    QSignalSpy err_spy(&serial, &IMavlinkTransport::errorOccurred);
    QSignalSpy state_spy(&serial, &IMavlinkTransport::connectionStateChanged);
    ASSERT_TRUE(err_spy.isValid());
    ASSERT_TRUE(state_spy.isValid());

    emit port->errorOccurred(QSerialPort::ResourceError);
    QCoreApplication::processEvents();

    EXPECT_EQ(err_spy.count(), 1);
    EXPECT_EQ(state_spy.count(), 0);
    EXPECT_FALSE(serial.isOpen());

    serial.close();
    serial.close();
    EXPECT_EQ(state_spy.count(), 0);
    EXPECT_FALSE(serial.isOpen());
}

} // namespace
