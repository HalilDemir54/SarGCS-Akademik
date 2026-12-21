#include <gtest/gtest.h>

#include <QBuffer>
#include <QImage>
#include <QLabel>
#include <QPushButton>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>

#include "core/mavlink/failsafe_monitor.hpp"
#include "ui/failsafe_banner_widget.hpp"
#include "ui/live_camera_widget.hpp"

using namespace sar::gcs;

namespace {

QByteArray makeJpegBytes(int w = 160, int h = 120) {
    QImage img(w, h, QImage::Format_RGB888);
    img.fill(QColor(40, 120, 200));
    QByteArray out;
    QBuffer buf(&out);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "JPG", 85);
    return out;
}

class MockMjpegServer final : public QObject {
public:
    explicit MockMjpegServer(QObject* parent = nullptr)
        : QObject(parent), server_(new QTcpServer(this)) {
        connect(server_, &QTcpServer::newConnection, this, [this]() {
            while (server_->hasPendingConnections()) {
                QTcpSocket* sock = server_->nextPendingConnection();
                connect(sock, &QTcpSocket::readyRead, this, [this, sock]() {
                    sock->readAll();
                    const QByteArray jpeg = makeJpegBytes(160, 120);
                    const QByteArray resp =
                        "HTTP/1.1 200 OK\r\n"
                        "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                        "Cache-Control: no-store\r\n\r\n"
                        "--frame\r\n"
                        "Content-Type: image/jpeg\r\n"
                        "Content-Length: " + QByteArray::number(jpeg.size()) + "\r\n\r\n" +
                        jpeg + "\r\n";
                    sock->write(resp);
                    sock->flush();
                });
            }
        });
    }

    bool start() { return server_->listen(QHostAddress::LocalHost, 0); }
    QString url() const {
        return QStringLiteral("http://127.0.0.1:%1/stream.mjpg").arg(server_->serverPort());
    }

private:
    QTcpServer* server_{nullptr};
};

} // namespace

TEST(FailsafeMonitorTest, DetectsBatteryGpsAndPacketLossAlerts) {
    FailsafeMonitor mon;
    VehicleState healthy;
    healthy.battery_v = 12.2;
    healthy.battery_pct = 80;
    healthy.gps_fix = GpsFixType::Fix3D;
    healthy.satellites_visible = 12;
    healthy.gps_hdop = 0.9;
    healthy.packet_loss_pct = 1.0;

    mon.evaluateState(healthy, LinkState::Connected, 1000);
    EXPECT_TRUE(mon.activeAlerts().isEmpty());
    EXPECT_EQ(mon.highestSeverity(), FailsafeSeverity::Ok);
    EXPECT_TRUE(mon.isReadyToArm());

    // Low warning state
    VehicleState warn = healthy;
    warn.battery_v = 10.6;
    warn.gps_hdop = 2.3;
    warn.packet_loss_pct = 20.0;
    mon.evaluateState(warn, LinkState::Connected, 2000);
    EXPECT_EQ(mon.highestSeverity(), FailsafeSeverity::Warning);
    EXPECT_EQ(mon.activeAlerts().size(), 3);
    EXPECT_TRUE(mon.isReadyToArm());

    // Critical state
    VehicleState crit = healthy;
    crit.battery_v = 9.9;
    crit.gps_fix = GpsFixType::NoFix;
    crit.satellites_visible = 2;
    mon.evaluateState(crit, LinkState::Connected, 3000);
    EXPECT_EQ(mon.highestSeverity(), FailsafeSeverity::Critical);
    EXPECT_FALSE(mon.isReadyToArm());
}

TEST(FailsafeMonitorTest, TranslatesPreArmAndClearsLatchedMessages) {
    FailsafeMonitor mon;
    VehicleState healthy;
    healthy.battery_v = 12.2;
    healthy.battery_pct = 85;
    healthy.gps_fix = GpsFixType::Fix3D;
    healthy.satellites_visible = 10;
    healthy.gps_hdop = 0.8;
    mon.evaluateState(healthy, LinkState::Connected, 1000);

    StatusLogEntry entry;
    entry.severity = 2;
    entry.text = QStringLiteral("PreArm: Compass not calibrated");
    mon.ingestStatusText(entry, 1500);

    ASSERT_EQ(mon.activeAlerts().size(), 1);
    EXPECT_EQ(mon.activeAlerts().first().code, QStringLiteral("PREARM"));
    EXPECT_EQ(mon.activeAlerts().first().severity, FailsafeSeverity::Critical);
    EXPECT_TRUE(mon.activeAlerts().first().detail.contains(QStringLiteral("Pusula")));
    EXPECT_FALSE(mon.isReadyToArm());

    mon.clearLatchedMessages();
    EXPECT_TRUE(mon.activeAlerts().isEmpty());
    EXPECT_TRUE(mon.isReadyToArm());
}

TEST(FailsafeBannerWidgetTest, UpdatesBadgeAndClearButtonAcrossStates) {
    FailsafeBannerWidget banner;
    auto* badge = banner.findChild<QLabel*>(QStringLiteral("failsafeSeverityBadge"));
    auto* clear_btn = banner.findChild<QPushButton*>(QStringLiteral("clearFailsafeButton"));
    ASSERT_NE(badge, nullptr);
    ASSERT_NE(clear_btn, nullptr);

    banner.setAlerts({}, FailsafeSeverity::Ok, LinkState::Disconnected);
    EXPECT_EQ(badge->text(), QStringLiteral("BAĞLI DEĞİL"));
    EXPECT_TRUE(clear_btn->isHidden());

    banner.setAlerts({}, FailsafeSeverity::Ok, LinkState::Connected);
    EXPECT_EQ(badge->text(), QStringLiteral("PRE-ARM OK"));
    EXPECT_TRUE(clear_btn->isHidden());

    FailsafeAlert alert{
        QStringLiteral("BATT_WARN"),
        FailsafeSeverity::Warning,
        QStringLiteral("BATARYA DÜŞÜK (10.60 V)"),
        QStringLiteral("Dönüşe hazırlanın."),
        1000,
    };
    banner.setAlerts({alert}, FailsafeSeverity::Warning, LinkState::Connected);
    EXPECT_EQ(badge->text(), QStringLiteral("UYARI"));
    EXPECT_FALSE(clear_btn->isHidden());

    alert.severity = FailsafeSeverity::Critical;
    banner.setAlerts({alert}, FailsafeSeverity::Critical, LinkState::Connected);
    EXPECT_EQ(badge->text(), QStringLiteral("FAILSAFE / KRİTİK"));
}

TEST(LiveCameraWidgetTest, ReceivesMultipartMjpegFrameFromLocalMockServer) {
    MockMjpegServer mock;
    ASSERT_TRUE(mock.start());

    LiveCameraWidget widget;
    widget.resize(360, 260);
    widget.setStreamUrl(mock.url());

    QSignalSpy frame_spy(&widget, &LiveCameraWidget::frameReceived);
    widget.startStream();

    ASSERT_TRUE(frame_spy.wait(4000));
    EXPECT_FALSE(widget.currentPixmap().isNull());
    EXPECT_EQ(widget.currentPixmap().width(), 160);
    EXPECT_EQ(widget.currentPixmap().height(), 120);
    widget.stopStream();
    EXPECT_FALSE(widget.isStreaming());
}
