#pragma once

#include <QNetworkAccessManager>
#include <QObject>
#include <QProcess>
#include <QString>
#include <QTimer>
#include <QUrl>

#include "vlm/vlm_types.hpp"

namespace sar::gcs {

/// Manages the bundled local llama-server.exe lifecycle via QProcess on 127.0.0.1.
/// Fail-safe Plan B: if the binary or Gemma 4 E4B GGUF files are missing or the
/// server crashes repeatedly, enters Unavailable/Error cleanly without impacting GCS.
class VlmSupervisor final : public QObject {
    Q_OBJECT

public:
    explicit VlmSupervisor(QObject* parent = nullptr);
    ~VlmSupervisor() override;

    void setConfig(const VlmConfig& config);
    [[nodiscard]] const VlmConfig& config() const noexcept;

    void start();
    void stop();

    [[nodiscard]] VlmServerState state() const noexcept;
    [[nodiscard]] bool isReady() const noexcept;
    [[nodiscard]] QString statusDetail() const;
    [[nodiscard]] QUrl chatCompletionsUrl() const;
    [[nodiscard]] QUrl healthUrl() const;

signals:
    void stateChanged(sar::gcs::VlmServerState state, const QString& detail);
    void logMessage(const QString& line);

private:
    void setState(VlmServerState state, const QString& detail);
    void launchProcess();
    void pollHealth();
    void handleProcessFinished(int exit_code, QProcess::ExitStatus exit_status);
    void handleProcessError(QProcess::ProcessError error);

    VlmConfig config_{};
    VlmServerState state_{VlmServerState::Stopped};
    QString status_detail_;
    QProcess* process_{nullptr};
    QNetworkAccessManager* nam_{nullptr};
    QTimer* health_timer_{nullptr};
    bool stopping_{false};
    int restart_count_{0};
    static constexpr int kMaxRestarts = 2;
};

} // namespace sar::gcs
