#include "ui/live_camera_widget.hpp"

#include <QCheckBox>
#include <QDateTime>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QResizeEvent>
#include <QUrl>
#include <QVBoxLayout>

namespace sar::gcs {

namespace {
constexpr int kMaxRxBufferBytes = 4 * 1024 * 1024;
constexpr int kReconnectDelayMs = 2000;
const QByteArray kJpegSoi = QByteArray::fromHex("ffd8");
const QByteArray kJpegEoi = QByteArray::fromHex("ffd9");
} // namespace

LiveCameraWidget::LiveCameraWidget(QWidget* parent)
    : QWidget(parent),
      nam_(new QNetworkAccessManager(this)),
      reconnect_timer_(new QTimer(this)) {
    setObjectName(QStringLiteral("liveCameraWidget"));
    reconnect_timer_->setSingleShot(true);
    reconnect_timer_->setInterval(kReconnectDelayMs);
    connect(reconnect_timer_, &QTimer::timeout, this, &LiveCameraWidget::openRequest);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    // Top URL & control bar
    auto* ctrl_row = new QHBoxLayout();
    ctrl_row->setSpacing(4);

    url_edit_ = new QLineEdit(QStringLiteral("http://sar-pi5.local:8080/stream.mjpg"), this);
    url_edit_->setObjectName(QStringLiteral("cameraUrlEdit"));
    url_edit_->setPlaceholderText(QStringLiteral("http://sar-pi5.local:8080/stream.mjpg veya http://<TAILSCALE_IP>:8080/stream.mjpg"));
    ctrl_row->addWidget(url_edit_, 1);

    toggle_button_ = new QPushButton(QStringLiteral("İzle"), this);
    toggle_button_->setObjectName(QStringLiteral("cameraToggleButton"));
    toggle_button_->setProperty("role", QStringLiteral("primary"));
    ctrl_row->addWidget(toggle_button_);

    root->addLayout(ctrl_row);

    // Video viewport
    video_label_ = new QLabel(QStringLiteral("Canlı akış kapalı — \"İzle\" ile bağlanın"), this);
    video_label_->setObjectName(QStringLiteral("cameraVideoLabel"));
    video_label_->setAlignment(Qt::AlignCenter);
    video_label_->setMinimumSize(180, 140);
    video_label_->setStyleSheet(
        QStringLiteral("background-color: #121417; border: 1px solid #3E434C; color: #949BA6;"));
    root->addWidget(video_label_, 1);

    // Bottom status & actions row
    auto* footer = new QHBoxLayout();
    footer->setSpacing(6);

    crosshair_check_ = new QCheckBox(QStringLiteral("Artı Kıl"), this);
    crosshair_check_->setObjectName(QStringLiteral("cameraCrosshairCheck"));
    crosshair_check_->setChecked(true);
    footer->addWidget(crosshair_check_);

    stats_label_ = new QLabel(QStringLiteral("0.0 FPS  |  -- x --"), this);
    stats_label_->setObjectName(QStringLiteral("cameraStatsLabel"));
    stats_label_->setProperty("tabular", true);
    stats_label_->setProperty("muted", true);
    footer->addWidget(stats_label_, 1);

    save_button_ = new QPushButton(QStringLiteral("Kare Kaydet"), this);
    save_button_->setObjectName(QStringLiteral("cameraSaveButton"));
    save_button_->setEnabled(false);
    footer->addWidget(save_button_);

    root->addLayout(footer);

    connect(toggle_button_, &QPushButton::clicked, this, [this]() {
        if (streaming_wanted_) {
            stopStream();
        } else {
            startStream();
        }
    });
    connect(save_button_, &QPushButton::clicked, this, &LiveCameraWidget::saveSnapshot);
    connect(crosshair_check_, &QCheckBox::toggled, this, [this](bool) {
        if (!current_pixmap_.isNull()) {
            renderFrame();
        }
    });
}

LiveCameraWidget::~LiveCameraWidget() {
    stopStream();
}

void LiveCameraWidget::setStreamUrl(const QString& url) {
    url_edit_->setText(url.trimmed());
}

QString LiveCameraWidget::streamUrl() const {
    return url_edit_->text().trimmed();
}

bool LiveCameraWidget::isStreaming() const noexcept {
    return streaming_wanted_;
}

QPixmap LiveCameraWidget::currentPixmap() const {
    return current_pixmap_;
}

void LiveCameraWidget::startStream() {
    const QUrl url(streamUrl());
    if (!url.isValid() || url.scheme().isEmpty()) {
        video_label_->setText(QStringLiteral("Geçersiz kamera URL"));
        emit streamStateChanged(false, QStringLiteral("Geçersiz URL"));
        return;
    }

    streaming_wanted_ = true;
    has_received_frame_ = false;
    fps_frames_ = 0;
    current_fps_ = 0.0;
    fps_timer_.restart();
    toggle_button_->setText(QStringLiteral("Durdur"));
    toggle_button_->setProperty("role", QStringLiteral("danger"));
    url_edit_->setEnabled(false);
    video_label_->setText(QStringLiteral("Pi 5 kameraya bağlanılıyor..."));
    openRequest();
}

void LiveCameraWidget::stopStream() {
    streaming_wanted_ = false;
    reconnect_timer_->stop();
    if (active_reply_) {
        QNetworkReply* reply = active_reply_;
        active_reply_.clear();
        reply->abort();
        reply->deleteLater();
    }
    rx_buffer_.clear();
    toggle_button_->setText(QStringLiteral("İzle"));
    toggle_button_->setProperty("role", QStringLiteral("primary"));
    url_edit_->setEnabled(true);
    emit streamStateChanged(false, QStringLiteral("Akış durduruldu"));
}

void LiveCameraWidget::openRequest() {
    if (!streaming_wanted_) {
        return;
    }
    if (active_reply_) {
        QNetworkReply* old = active_reply_;
        active_reply_.clear();
        old->abort();
        old->deleteLater();
    }
    rx_buffer_.clear();

    const QUrl url(streamUrl());
    QNetworkRequest req(url);
    req.setRawHeader("Connection", "keep-alive");
    QNetworkReply* reply = nam_->get(req);
    active_reply_ = reply;

    connect(reply, &QNetworkReply::readyRead, this, [this, reply]() {
        if (active_reply_ != reply) {
            return;
        }
        processIncomingData(reply->readAll());
    });

    connect(reply, &QNetworkReply::finished, this, [this, reply]() {
        if (active_reply_ != reply) {
            reply->deleteLater();
            return;
        }
        const QString err = reply->errorString();
        active_reply_.clear();
        reply->deleteLater();
        if (streaming_wanted_) {
            scheduleReconnect(err);
        }
    });
}

void LiveCameraWidget::processIncomingData(const QByteArray& chunk) {
    if (chunk.isEmpty()) {
        return;
    }
    rx_buffer_.append(chunk);
    if (rx_buffer_.size() > kMaxRxBufferBytes) {
        rx_buffer_.clear();
        return;
    }

    while (true) {
        const int soi = rx_buffer_.indexOf(kJpegSoi);
        if (soi < 0) {
            if (rx_buffer_.size() > 2) {
                rx_buffer_.remove(0, rx_buffer_.size() - 2);
            }
            return;
        }
        if (soi > 0) {
            rx_buffer_.remove(0, soi);
        }
        const int eoi = rx_buffer_.indexOf(kJpegEoi, 2);
        if (eoi < 0) {
            return; // Wait for more bytes
        }

        const int frame_len = eoi + 2;
        const QByteArray jpeg = rx_buffer_.left(frame_len);
        rx_buffer_.remove(0, frame_len);

        QImage img;
        if (!img.loadFromData(jpeg, "JPG") || img.isNull()) {
            continue;
        }

        current_pixmap_ = QPixmap::fromImage(img);
        save_button_->setEnabled(true);

        if (!has_received_frame_) {
            has_received_frame_ = true;
            emit streamStateChanged(true, QStringLiteral("Canlı akış aktif"));
        }

        ++fps_frames_;
        const qint64 elapsed_ms = fps_timer_.elapsed();
        if (elapsed_ms >= 500) {
            current_fps_ = (static_cast<double>(fps_frames_) * 1000.0) /
                           static_cast<double>(elapsed_ms);
            fps_frames_ = 0;
            fps_timer_.restart();
        }
        stats_label_->setText(QStringLiteral("%1 FPS  |  %2 x %3")
                                  .arg(current_fps_, 0, 'f', 1)
                                  .arg(img.width())
                                  .arg(img.height()));
        renderFrame();
        emit frameReceived(img.width(), img.height(), current_fps_);
    }
}

void LiveCameraWidget::renderFrame() {
    if (current_pixmap_.isNull()) {
        return;
    }
    const QSize target_sz = video_label_->size() - QSize(2, 2);
    if (target_sz.width() <= 1 || target_sz.height() <= 1) {
        return;
    }
    QPixmap scaled = current_pixmap_.scaled(
        target_sz, Qt::KeepAspectRatio, Qt::SmoothTransformation);

    if (crosshair_check_ != nullptr && crosshair_check_->isChecked()) {
        QPainter painter(&scaled);
        QPen pen(QColor(88, 166, 255, 190));
        pen.setWidth(1);
        painter.setPen(pen);
        const int cx = scaled.width() / 2;
        const int cy = scaled.height() / 2;
        painter.drawLine(cx - 14, cy, cx - 4, cy);
        painter.drawLine(cx + 4, cy, cx + 14, cy);
        painter.drawLine(cx, cy - 14, cx, cy - 4);
        painter.drawLine(cx, cy + 4, cx, cy + 14);
    }

    video_label_->setPixmap(scaled);
}

void LiveCameraWidget::saveSnapshot() {
    if (current_pixmap_.isNull()) {
        return;
    }
    const QString default_name = QStringLiteral("pi5_snapshot_%1.jpg")
                                     .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Kamera Karesini Kaydet"),
        default_name,
        QStringLiteral("JPEG Görsel (*.jpg *.jpeg)"));
    if (!path.isEmpty()) {
        current_pixmap_.save(path, "JPG", 92);
    }
}

void LiveCameraWidget::scheduleReconnect(const QString& reason) {
    video_label_->setText(
        QStringLiteral("Akış kesildi (%1) — yeniden bağlanılıyor...").arg(reason.left(60)));
    emit streamStateChanged(false, reason);
    reconnect_timer_->start();
}

void LiveCameraWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (!current_pixmap_.isNull()) {
        renderFrame();
    }
}

} // namespace sar::gcs
