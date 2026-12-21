#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include <QHash>
#include <QList>
#include <QMetaType>
#include <QObject>
#include <QPointer>
#include <QSet>
#include <QString>
#include <QTimer>

#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"

namespace sar::gcs {

struct ParamEntry {
    QString name;
    float value{0.0f};
    quint8 type{0};
    quint16 index{0};
};

struct ParamDiff {
    QString name;
    float current_value{0.0f};
    float file_value{0.0f};
    bool exists_on_vehicle{false};
};

/// Manages MAVLink parameter synchronization, missing-index recovery,
/// queued parameter writes, and Mission Planner compatible .param files.
class ParameterManager final : public QObject {
    Q_OBJECT

public:
    explicit ParameterManager(MavlinkSession* session, QObject* parent = nullptr);

    void setRetryIntervalMs(int ms); // default 800; clamp >= 10
    [[nodiscard]] int retryIntervalMs() const noexcept;

    void requestAllParameters();
    void setParameter(const QString& name, float value, quint8 type = 9 /* MAV_PARAM_TYPE_REAL32 */);

    [[nodiscard]] QList<ParamEntry> parameters() const;
    [[nodiscard]] std::optional<ParamEntry> findParameter(const QString& name) const;
    [[nodiscard]] bool isSyncing() const noexcept;

    [[nodiscard]] static QList<ParamEntry> parseParamFile(const QString& path, QString* error_out = nullptr);
    [[nodiscard]] bool exportParamFile(const QString& path, QString* error_out = nullptr) const;
    [[nodiscard]] QList<ParamDiff> diffAgainstFile(const QString& path, QString* error_out = nullptr) const;
    bool importParamFile(const QString& path, QString* error_out = nullptr);

signals:
    void progressChanged(int received, int total);
    void parametersSynced(const QList<ParamEntry>& params);
    void parameterSyncTimedOut(const QList<quint16>& missing_indices, const QString& reason);
    void parameterUpdated(const ParamEntry& entry);
    void parameterWriteFailed(const QString& name, const QString& reason);

private slots:
    void onParamValueReceived(const QString& name, float value, quint8 type, quint16 count, quint16 index);
    void onSyncTimeout();
    void onWriteTimeout();

private:
    struct PendingWrite {
        QString name;
        float value{0.0f};
        quint8 type{9};
        int retries_sent{0};
    };

    [[nodiscard]] bool sendParamRequestList();
    [[nodiscard]] bool sendParamRequestRead(quint16 index);
    [[nodiscard]] bool sendParamSet(const PendingWrite& write);
    [[nodiscard]] QList<quint16> missingIndices() const;
    void dispatchNextWrite();

    QPointer<MavlinkSession> session_;
    mavlink_status_t tx_status_{};

    int retry_interval_ms_{800};

    QHash<QString, ParamEntry> params_;
    bool syncing_{false};
    quint16 total_count_{0};
    QSet<quint16> received_indices_;
    int sync_retry_rounds_{0};
    QTimer sync_timer_;

    std::deque<PendingWrite> write_queue_;
    bool write_in_flight_{false};
    QTimer write_timer_;
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::ParamEntry)
Q_DECLARE_METATYPE(sar::gcs::ParamDiff)
