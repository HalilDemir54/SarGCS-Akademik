#pragma once

#include <deque>

#include <QElapsedTimer>
#include <QNetworkAccessManager>
#include <QObject>
#include <QPointer>
#include <QTimer>
#include <QUrl>

#include "vlm/vlm_types.hpp"

class QNetworkReply;

namespace sar::gcs {

/// Asynchronous FIFO VLM inference queue talking to local llama-server over HTTP.
/// Enforces <= 30 s per-image timeout and non-blocking Plan B failure reporting.
class VlmWorker final : public QObject {
    Q_OBJECT

public:
    explicit VlmWorker(QObject* parent = nullptr);
    ~VlmWorker() override;

    void setEndpoint(const QUrl& chat_completions_url);
    [[nodiscard]] QUrl endpoint() const;

    void setEnabled(bool enabled);
    [[nodiscard]] bool isEnabled() const noexcept;

    void setTimeoutMs(int timeout_ms);
    void setRoiSettings(int max_dim_px, double margin_ratio);

    void enqueue(const VlmRequest& request);
    void cancelAll();

    [[nodiscard]] int queueLength() const noexcept;
    [[nodiscard]] bool isBusy() const noexcept;

signals:
    void jobStarted(std::uint32_t target_id, const QString& event_uuid);
    void jobFinished(const sar::gcs::VlmJobResult& result);
    void queueLengthChanged(int pending_count);

private:
    void pumpNext();
    void finishActive(bool success,
                      const std::optional<sar::msg::VlmAssessment>& assessment,
                      const QString& error_message);

    QNetworkAccessManager* nam_{nullptr};
    QTimer* timeout_timer_{nullptr};
    QUrl endpoint_{QStringLiteral("http://127.0.0.1:18080/v1/chat/completions")};
    bool enabled_{false};
    int timeout_ms_{30000};
    int roi_max_dim_px_{512};
    double roi_margin_ratio_{0.40};

    std::deque<VlmRequest> queue_;
    bool active_{false};
    VlmRequest active_req_{};
    QElapsedTimer active_timer_;
    QPointer<QNetworkReply> active_reply_;
};

} // namespace sar::gcs
