#pragma once

#include <cstdint>
#include <vector>

#include <QList>
#include <QObject>
#include <QSqlDatabase>
#include <QString>
#include <QTimer>

#include "core/mavlink/vehicle_state.hpp"

class QSaveFile;

namespace sar::gcs {

/// SQLite WAL telemetry & STATUSTEXT logger with 5 Hz batched writes
/// and RFC-4180 compliant CSV export.
class SessionDatabase final : public QObject {
    Q_OBJECT

public:
    explicit SessionDatabase(
        QString db_path = QStringLiteral("data/sessions/sar_gcs_sessions.sqlite"),
        QObject* parent = nullptr);
    ~SessionDatabase() override;

    void setFlushIntervalMs(int ms); // default 200 (5 Hz); clamp >= 10
    [[nodiscard]] bool open();
    void close();
    [[nodiscard]] bool isOpen() const noexcept;

    qint64 startSession(const QString& transport_desc, const QString& notes = QString());
    void enqueueTelemetry(qint64 ts_ms, const VehicleState& state);
    void logStatusText(const StatusLogEntry& entry);
    bool flush();
    void endSession();

    [[nodiscard]] bool exportSessionCsv(qint64 session_id, const QString& csv_path,
                                        QString* error_out = nullptr);
    [[nodiscard]] bool exportStatusLogsCsv(qint64 session_id, const QString& csv_path,
                                           QString* error_out = nullptr);
    [[nodiscard]] int sessionCount() const;
    [[nodiscard]] QList<qint64> sessionIds() const;
    [[nodiscard]] qint64 activeSessionId() const noexcept;

    [[nodiscard]] static QString escapeCsvField(const QString& value);

private:
    struct PendingTelemetryRow {
        qint64 session_id{0};
        qint64 ts_ms{0};
        VehicleState state{};
    };

    struct PendingStatusLogRow {
        qint64 session_id{0};
        qint64 ts_ms{0};
        std::uint8_t severity{6};
        QString text;
    };

    [[nodiscard]] bool sessionExists(qint64 session_id) const;
    [[nodiscard]] bool prepareCsvExport(qint64 session_id, const QString& csv_path,
                                        QSaveFile& out_file, QString* error_out);

    QString db_path_;
    QString conn_name_;
    QSqlDatabase db_;
    bool is_open_{false};
    qint64 active_session_id_{-1};
    int flush_interval_ms_{200};

    QTimer flush_timer_;
    std::vector<PendingTelemetryRow> pending_telemetry_;
    std::vector<PendingStatusLogRow> pending_logs_;
};

} // namespace sar::gcs
