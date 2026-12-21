#include "vlm/vlm_worker.hpp"

#include <QNetworkReply>
#include <QNetworkRequest>

#include "vlm/vlm_utils.hpp"

namespace sar::gcs {

VlmWorker::VlmWorker(QObject* parent)
    : QObject(parent),
      nam_(new QNetworkAccessManager(this)),
      timeout_timer_(new QTimer(this)) {
    timeout_timer_->setSingleShot(true);
    connect(timeout_timer_, &QTimer::timeout, this, [this]() {
        if (!active_) {
            return;
        }
        if (active_reply_) {
            active_reply_->abort();
        }
        finishActive(false, std::nullopt,
                     QStringLiteral("VLM isteği zaman aşımına uğradı (%1 sn)")
                         .arg(timeout_ms_ / 1000.0, 0, 'f', 1));
    });
}

VlmWorker::~VlmWorker() {
    cancelAll();
}

void VlmWorker::setEndpoint(const QUrl& chat_completions_url) {
    endpoint_ = chat_completions_url;
}

QUrl VlmWorker::endpoint() const {
    return endpoint_;
}

void VlmWorker::setEnabled(bool enabled) {
    enabled_ = enabled;
    if (enabled_) {
        pumpNext();
    }
}

bool VlmWorker::isEnabled() const noexcept {
    return enabled_;
}

void VlmWorker::setTimeoutMs(int timeout_ms) {
    timeout_ms_ = std::max(1000, timeout_ms);
}

void VlmWorker::setRoiSettings(int max_dim_px, double margin_ratio) {
    roi_max_dim_px_ = std::max(64, max_dim_px);
    roi_margin_ratio_ = std::max(0.0, margin_ratio);
}

void VlmWorker::enqueue(const VlmRequest& request) {
    if (!enabled_) {
        VlmJobResult res;
        res.target_id = request.target_id;
        res.event_uuid = request.event_uuid;
        res.success = false;
        res.error_message = QStringLiteral("VLM motoru şu an hazır değil (B Planı aktif)");
        emit jobFinished(res);
        return;
    }

    // Deduplicate pending requests for the same target_id
    for (const auto& item : queue_) {
        if (item.target_id == request.target_id && item.event_uuid == request.event_uuid) {
            return;
        }
    }
    if (active_ && active_req_.target_id == request.target_id &&
        active_req_.event_uuid == request.event_uuid) {
        return;
    }

    queue_.push_back(request);
    emit queueLengthChanged(static_cast<int>(queue_.size()));
    pumpNext();
}

void VlmWorker::cancelAll() {
    timeout_timer_->stop();
    queue_.clear();
    if (active_reply_) {
        active_reply_->abort();
        active_reply_->deleteLater();
        active_reply_.clear();
    }
    active_ = false;
    emit queueLengthChanged(0);
}

int VlmWorker::queueLength() const noexcept {
    return static_cast<int>(queue_.size());
}

bool VlmWorker::isBusy() const noexcept {
    return active_;
}

void VlmWorker::pumpNext() {
    if (active_ || !enabled_ || queue_.empty()) {
        return;
    }

    active_req_ = queue_.front();
    queue_.pop_front();
    active_ = true;
    active_timer_.restart();
    emit queueLengthChanged(static_cast<int>(queue_.size()));
    emit jobStarted(active_req_.target_id, active_req_.event_uuid);

    const auto roi_jpeg = cropRoiToJpeg(
        active_req_.full_jpeg_bytes,
        active_req_.bbox_norm,
        roi_margin_ratio_,
        roi_max_dim_px_);
    if (!roi_jpeg.has_value()) {
        finishActive(false, std::nullopt, QStringLiteral("Görüntü ROI kırpma başarısız"));
        return;
    }

    const QByteArray body = buildVlmChatRequestJson(*roi_jpeg);
    QNetworkRequest req(endpoint_);
    req.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));

    QNetworkReply* reply = nam_->post(req, body);
    active_reply_ = reply;
    timeout_timer_->start(timeout_ms_);

    connect(reply, &QNetworkReply::finished, this, [this, reply]() {
        if (!active_ || active_reply_ != reply) {
            reply->deleteLater();
            return;
        }
        timeout_timer_->stop();
        const int http_status =
            reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        const QByteArray raw = reply->readAll();
        const QNetworkReply::NetworkError net_err = reply->error();
        const QString err_str = reply->errorString();
        active_reply_.clear();
        reply->deleteLater();

        if (net_err != QNetworkReply::NoError || http_status < 200 || http_status >= 300) {
            finishActive(false, std::nullopt,
                         QStringLiteral("VLM HTTP hatası (%1): %2")
                             .arg(http_status)
                             .arg(err_str));
            return;
        }

        QString parse_err;
        const auto parsed = parseVlmChatResponse(raw, &parse_err);
        if (!parsed.has_value()) {
            finishActive(false, std::nullopt, parse_err);
            return;
        }
        finishActive(true, parsed, QString());
    });
}

void VlmWorker::finishActive(bool success,
                             const std::optional<sar::msg::VlmAssessment>& assessment,
                             const QString& error_message) {
    VlmJobResult res;
    res.target_id = active_req_.target_id;
    res.event_uuid = active_req_.event_uuid;
    res.success = success;
    res.latency_ms = active_timer_.elapsed();
    if (assessment.has_value()) {
        res.assessment = *assessment;
    }
    res.error_message = error_message;

    active_ = false;
    active_req_ = {};
    emit jobFinished(res);
    pumpNext();
}

} // namespace sar::gcs
