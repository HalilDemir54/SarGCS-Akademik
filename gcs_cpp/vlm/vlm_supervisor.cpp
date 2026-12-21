#include "vlm/vlm_supervisor.hpp"

#include <QFileInfo>
#include <QNetworkReply>
#include <QNetworkRequest>

namespace sar::gcs {

VlmSupervisor::VlmSupervisor(QObject* parent)
    : QObject(parent),
      process_(new QProcess(this)),
      nam_(new QNetworkAccessManager(this)),
      health_timer_(new QTimer(this)) {
    health_timer_->setInterval(1500);

    connect(health_timer_, &QTimer::timeout, this, &VlmSupervisor::pollHealth);
    connect(process_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished),
            this, &VlmSupervisor::handleProcessFinished);
    connect(process_, &QProcess::errorOccurred,
            this, &VlmSupervisor::handleProcessError);
    connect(process_, &QProcess::readyReadStandardError, this, [this]() {
        const QString err_txt = QString::fromUtf8(process_->readAllStandardError()).trimmed();
        if (!err_txt.isEmpty()) {
            emit logMessage(QStringLiteral("[VLM] ") + err_txt.left(240));
        }
    });
}

VlmSupervisor::~VlmSupervisor() {
    stop();
}

void VlmSupervisor::setConfig(const VlmConfig& config) {
    config_ = config;
}

const VlmConfig& VlmSupervisor::config() const noexcept {
    return config_;
}

VlmServerState VlmSupervisor::state() const noexcept {
    return state_;
}

bool VlmSupervisor::isReady() const noexcept {
    return state_ == VlmServerState::Ready;
}

QString VlmSupervisor::statusDetail() const {
    return status_detail_;
}

QUrl VlmSupervisor::chatCompletionsUrl() const {
    return QUrl(QStringLiteral("http://%1:%2/v1/chat/completions")
                    .arg(config_.host)
                    .arg(config_.port));
}

QUrl VlmSupervisor::healthUrl() const {
    return QUrl(QStringLiteral("http://%1:%2/health")
                    .arg(config_.host)
                    .arg(config_.port));
}

void VlmSupervisor::start() {
    stopping_ = false;
    restart_count_ = 0;

    if (config_.server_binary_path.isEmpty() || !QFileInfo::exists(config_.server_binary_path)) {
        setState(VlmServerState::Unavailable,
                 QStringLiteral("llama-server.exe bulunamadı (B Planı: harita ve tespitler kesintisiz)"));
        return;
    }
    if (config_.model_path.isEmpty() || !QFileInfo::exists(config_.model_path)) {
        setState(VlmServerState::Unavailable,
                 QStringLiteral("Gemma 4 E4B GGUF modeli bulunamadı (models/gemma4-e4b/)"));
        return;
    }
    if (config_.mmproj_path.isEmpty() || !QFileInfo::exists(config_.mmproj_path)) {
        setState(VlmServerState::Unavailable,
                 QStringLiteral("Gemma 4 mmproj GGUF dosyası bulunamadı (models/gemma4-e4b/)"));
        return;
    }

    if (process_->state() != QProcess::NotRunning) {
        return;
    }
    launchProcess();
}

void VlmSupervisor::stop() {
    stopping_ = true;
    health_timer_->stop();
    if (process_->state() != QProcess::NotRunning) {
        process_->terminate();
        if (!process_->waitForFinished(1500)) {
            process_->kill();
            process_->waitForFinished(1500);
        }
    }
    if (state_ != VlmServerState::Stopped && state_ != VlmServerState::Unavailable) {
        setState(VlmServerState::Stopped, QStringLiteral("VLM sunucusu durduruldu"));
    }
}

void VlmSupervisor::setState(VlmServerState state, const QString& detail) {
    if (state_ == state && status_detail_ == detail) {
        return;
    }
    state_ = state;
    status_detail_ = detail;
    emit stateChanged(state_, status_detail_);
}

void VlmSupervisor::launchProcess() {
    QStringList args;
    args << QStringLiteral("-m") << config_.model_path
         << QStringLiteral("--mmproj") << config_.mmproj_path
         << QStringLiteral("--host") << config_.host
         << QStringLiteral("--port") << QString::number(config_.port)
         << QStringLiteral("-c") << QString::number(config_.ctx_size)
         << QStringLiteral("-ngl") << QString::number(config_.gpu_layers)
         << QStringLiteral("-fit") << QStringLiteral("off")
         << QStringLiteral("-np") << QStringLiteral("1")
         << QStringLiteral("--cache-ram") << QStringLiteral("0")
         << QStringLiteral("--reasoning") << QStringLiteral("off")
         << QStringLiteral("--reasoning-budget") << QStringLiteral("0");
    if (config_.gpu_layers == 0) {
        args << QStringLiteral("--device") << QStringLiteral("none");
    }

    const QFileInfo bin_info(config_.server_binary_path);
    process_->setWorkingDirectory(bin_info.absolutePath());
    setState(VlmServerState::Starting,
             QStringLiteral("llama-server başlatılıyor (%1:%2)...")
                 .arg(config_.host)
                 .arg(config_.port));
    emit logMessage(QStringLiteral("[VLM] Başlatılıyor: %1 %2")
                        .arg(config_.server_binary_path, args.join(QLatin1Char(' '))));
    process_->start(config_.server_binary_path, args);
    health_timer_->start();
}

void VlmSupervisor::pollHealth() {
    if (stopping_ || process_->state() == QProcess::NotRunning) {
        return;
    }
    QNetworkRequest req(healthUrl());
    req.setTransferTimeout(1200);
    QNetworkReply* reply = nam_->get(req);
    connect(reply, &QNetworkReply::finished, this, [this, reply]() {
        const int http_status =
            reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
        const bool ok = (reply->error() == QNetworkReply::NoError && http_status == 200);
        reply->deleteLater();
        if (stopping_) {
            return;
        }
        if (ok && state_ != VlmServerState::Ready) {
            setState(VlmServerState::Ready,
                     QStringLiteral("Gemma 4 E4B hazır (%1:%2)")
                         .arg(config_.host)
                         .arg(config_.port));
            health_timer_->setInterval(5000);
        }
    });
}

void VlmSupervisor::handleProcessFinished(int exit_code, QProcess::ExitStatus exit_status) {
    health_timer_->stop();
    if (stopping_) {
        return;
    }
    if (restart_count_ < kMaxRestarts) {
        ++restart_count_;
        emit logMessage(QStringLiteral("[VLM] Süreç kapandı (kod=%1), yeniden başlatılıyor (%2/%3)")
                            .arg(exit_code)
                            .arg(restart_count_)
                            .arg(kMaxRestarts));
        QTimer::singleShot(1500, this, [this]() {
            if (!stopping_) {
                launchProcess();
            }
        });
        return;
    }
    setState(VlmServerState::Error,
             QStringLiteral("VLM süreci durdu (kod=%1, durum=%2) — B Planı aktif")
                 .arg(exit_code)
                 .arg(static_cast<int>(exit_status)));
}

void VlmSupervisor::handleProcessError(QProcess::ProcessError error) {
    if (stopping_) {
        return;
    }
    if (error == QProcess::FailedToStart) {
        health_timer_->stop();
        setState(VlmServerState::Error,
                 QStringLiteral("llama-server.exe başlatılamadı — B Planı aktif"));
    }
}

} // namespace sar::gcs
