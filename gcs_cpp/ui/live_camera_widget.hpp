#pragma once

#include <QByteArray>
#include <QElapsedTimer>
#include <QNetworkAccessManager>
#include <QPixmap>
#include <QPointer>
#include <QString>
#include <QTimer>
#include <QWidget>

class QCheckBox;
class QLabel;
class QLineEdit;
class QNetworkReply;
class QPushButton;
class QResizeEvent;

namespace sar::gcs {

/// Pure C++ streaming MJPEG viewer for Raspberry Pi 5 live camera feed.
/// Extracts JPEG frames (SOI 0xFFD8 .. EOI 0xFFD9) over HTTP without FFmpeg/QtMultimedia.
class LiveCameraWidget final : public QWidget {
    Q_OBJECT

public:
    explicit LiveCameraWidget(QWidget* parent = nullptr);
    ~LiveCameraWidget() override;

    void setStreamUrl(const QString& url);
    [[nodiscard]] QString streamUrl() const;

    void startStream();
    void stopStream();

    [[nodiscard]] bool isStreaming() const noexcept;
    [[nodiscard]] QPixmap currentPixmap() const;

signals:
    void streamStateChanged(bool streaming, const QString& detail);
    void frameReceived(int width_px, int height_px, double fps);

protected:
    void resizeEvent(QResizeEvent* event) override;

private:
    void openRequest();
    void processIncomingData(const QByteArray& chunk);
    void renderFrame();
    void saveSnapshot();
    void scheduleReconnect(const QString& reason);

    QLineEdit* url_edit_{nullptr};
    QPushButton* toggle_button_{nullptr};
    QPushButton* save_button_{nullptr};
    QCheckBox* crosshair_check_{nullptr};
    QLabel* video_label_{nullptr};
    QLabel* stats_label_{nullptr};

    QNetworkAccessManager* nam_{nullptr};
    QPointer<QNetworkReply> active_reply_;
    QTimer* reconnect_timer_{nullptr};

    QByteArray rx_buffer_;
    QPixmap current_pixmap_;
    QElapsedTimer fps_timer_;
    int fps_frames_{0};
    double current_fps_{0.0};
    bool streaming_wanted_{false};
    bool has_received_frame_{false};
};

} // namespace sar::gcs
