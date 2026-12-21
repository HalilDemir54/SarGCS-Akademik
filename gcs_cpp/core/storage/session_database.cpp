#include "core/storage/session_database.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>

#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QSaveFile>
#include <QSqlError>
#include <QSqlQuery>
#include <QStringList>
#include <QVariant>

namespace sar::gcs {

namespace {

constexpr int kDefaultFlushIntervalMs = 200;
constexpr int kMinFlushIntervalMs = 10;

std::atomic<quint64> g_session_db_conn_seq{0};

void setError(QString* error_out, const QString& message) {
    if (error_out != nullptr) {
        *error_out = message;
    }
}

[[nodiscard]] double sanitizeFinite(double value) noexcept {
    return std::isfinite(value) ? value : 0.0;
}

[[nodiscard]] bool writeAllBytes(QSaveFile& file, const QByteArray& bytes, QString* error_out) {
    if (file.write(bytes) != bytes.size()) {
        setError(error_out, file.errorString());
        file.cancelWriting();
        return false;
    }
    return true;
}

} // namespace

SessionDatabase::SessionDatabase(QString db_path, QObject* parent)
    : QObject(parent),
      db_path_(std::move(db_path)),
      flush_interval_ms_(kDefaultFlushIntervalMs) {
    flush_timer_.setInterval(flush_interval_ms_);
    flush_timer_.setTimerType(Qt::CoarseTimer);
    connect(&flush_timer_, &QTimer::timeout, this, [this]() {
        flush();
    });
}

SessionDatabase::~SessionDatabase() {
    close();
}

void SessionDatabase::setFlushIntervalMs(int ms) {
    flush_interval_ms_ = std::max(kMinFlushIntervalMs, ms);
    flush_timer_.setInterval(flush_interval_ms_);
}

bool SessionDatabase::open() {
    if (is_open_) {
        return true;
    }

    if (db_path_.isEmpty()) {
        return false;
    }

    if (db_path_ != QStringLiteral(":memory:")) {
        const QDir parent_dir = QFileInfo(db_path_).dir();
        if (!parent_dir.exists() && !parent_dir.mkpath(QStringLiteral("."))) {
            return false;
        }
    }

    const quint64 seq = g_session_db_conn_seq.fetch_add(1, std::memory_order_relaxed) + 1;
    conn_name_ = QStringLiteral("sar_session_db_%1").arg(seq);

    db_ = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), conn_name_);
    db_.setDatabaseName(db_path_);
    if (!db_.open()) {
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn_name_);
        conn_name_.clear();
        return false;
    }

    bool schema_ok = false;
    {
        QSqlQuery query(db_);
        const bool pragma_wal = query.exec(QStringLiteral("PRAGMA journal_mode=WAL;"));
        const bool pragma_sync = query.exec(QStringLiteral("PRAGMA synchronous=NORMAL;"));
        const bool pragma_fk = query.exec(QStringLiteral("PRAGMA foreign_keys=ON;"));

        const bool tbl_ver = query.exec(QStringLiteral(
            "CREATE TABLE IF NOT EXISTS schema_version ("
            "version INTEGER PRIMARY KEY);"));
        const bool seed_ver = query.exec(QStringLiteral(
            "INSERT OR IGNORE INTO schema_version(version) VALUES(1);"));

        const bool tbl_sessions = query.exec(QStringLiteral(
            "CREATE TABLE IF NOT EXISTS sessions ("
            "id INTEGER PRIMARY KEY AUTOINCREMENT, "
            "started_at_ms INTEGER NOT NULL, "
            "ended_at_ms INTEGER, "
            "transport_desc TEXT NOT NULL, "
            "notes TEXT DEFAULT '');"));

        const bool tbl_tel = query.exec(QStringLiteral(
            "CREATE TABLE IF NOT EXISTS telemetry_samples ("
            "id INTEGER PRIMARY KEY AUTOINCREMENT, "
            "session_id INTEGER NOT NULL REFERENCES sessions(id) ON DELETE CASCADE, "
            "ts_ms INTEGER NOT NULL, "
            "lat REAL NOT NULL, "
            "lon REAL NOT NULL, "
            "rel_alt_m REAL NOT NULL, "
            "amsl_alt_m REAL NOT NULL, "
            "roll_deg REAL NOT NULL, "
            "pitch_deg REAL NOT NULL, "
            "yaw_deg REAL NOT NULL, "
            "groundspeed_mps REAL NOT NULL, "
            "climbrate_mps REAL NOT NULL, "
            "battery_v REAL NOT NULL, "
            "battery_pct INTEGER NOT NULL, "
            "gps_fix INTEGER NOT NULL, "
            "sats INTEGER NOT NULL, "
            "hdop REAL NOT NULL, "
            "flight_mode TEXT NOT NULL, "
            "armed INTEGER NOT NULL);"));

        const bool tbl_logs = query.exec(QStringLiteral(
            "CREATE TABLE IF NOT EXISTS statustext_logs ("
            "id INTEGER PRIMARY KEY AUTOINCREMENT, "
            "session_id INTEGER NOT NULL REFERENCES sessions(id) ON DELETE CASCADE, "
            "ts_ms INTEGER NOT NULL, "
            "severity INTEGER NOT NULL, "
            "text TEXT NOT NULL);"));

        schema_ok = pragma_wal && pragma_sync && pragma_fk && tbl_ver && seed_ver &&
                    tbl_sessions && tbl_tel && tbl_logs;
    }

    if (!schema_ok) {
        db_.close();
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn_name_);
        conn_name_.clear();
        return false;
    }

    is_open_ = true;
    flush_timer_.start(flush_interval_ms_);
    return true;
}

void SessionDatabase::close() {
    flush_timer_.stop();

    if (is_open_) {
        if (active_session_id_ > 0) {
            endSession();
        } else {
            flush();
        }
    }

    pending_telemetry_.clear();
    pending_logs_.clear();
    active_session_id_ = -1;

    if (!conn_name_.isEmpty()) {
        const QString conn = conn_name_;
        conn_name_.clear();
        is_open_ = false;
        if (db_.isOpen()) {
            db_.close();
        }
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn);
    } else {
        is_open_ = false;
    }
}

bool SessionDatabase::isOpen() const noexcept {
    return is_open_;
}

qint64 SessionDatabase::startSession(const QString& transport_desc, const QString& notes) {
    if (!is_open_) {
        return -1;
    }

    if (active_session_id_ > 0) {
        endSession();
    }

    const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
    qint64 inserted_id = -1;
    {
        QSqlQuery query(db_);
        query.prepare(QStringLiteral(
            "INSERT INTO sessions (started_at_ms, transport_desc, notes) "
            "VALUES (?, ?, ?);"));
        query.addBindValue(now_ms);
        query.addBindValue(transport_desc);
        query.addBindValue(notes);
        if (query.exec()) {
            inserted_id = query.lastInsertId().toLongLong();
        }
    }

    if (inserted_id > 0) {
        active_session_id_ = inserted_id;
    }
    return inserted_id;
}

void SessionDatabase::enqueueTelemetry(qint64 ts_ms, const VehicleState& state) {
    if (!is_open_ || active_session_id_ <= 0) {
        return;
    }

    const qint64 effective_ts = (ts_ms >= 0) ? ts_ms : QDateTime::currentMSecsSinceEpoch();
    pending_telemetry_.push_back(PendingTelemetryRow{active_session_id_, effective_ts, state});
}

void SessionDatabase::logStatusText(const StatusLogEntry& entry) {
    if (!is_open_ || active_session_id_ <= 0) {
        return;
    }

    const qint64 effective_ts = (entry.ts_ms > 0) ? entry.ts_ms : QDateTime::currentMSecsSinceEpoch();
    pending_logs_.push_back(
        PendingStatusLogRow{active_session_id_, effective_ts, entry.severity, entry.text});
}

bool SessionDatabase::flush() {
    if (!is_open_) {
        return false;
    }
    if (pending_telemetry_.empty() && pending_logs_.empty()) {
        return true;
    }

    bool committed = false;
    {
        QSqlQuery tx_query(db_);
        if (!tx_query.exec(QStringLiteral("BEGIN IMMEDIATE;"))) {
            return false;
        }

        bool ok = true;

        if (!pending_telemetry_.empty()) {
            QSqlQuery tel_query(db_);
            ok = tel_query.prepare(QStringLiteral(
                "INSERT INTO telemetry_samples ("
                "session_id, ts_ms, lat, lon, rel_alt_m, amsl_alt_m, "
                "roll_deg, pitch_deg, yaw_deg, groundspeed_mps, climbrate_mps, "
                "battery_v, battery_pct, gps_fix, sats, hdop, flight_mode, armed) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);"));

            if (ok) {
                for (const PendingTelemetryRow& row : pending_telemetry_) {
                    tel_query.addBindValue(row.session_id);
                    tel_query.addBindValue(row.ts_ms);
                    tel_query.addBindValue(sanitizeFinite(row.state.position.lat_deg));
                    tel_query.addBindValue(sanitizeFinite(row.state.position.lon_deg));
                    tel_query.addBindValue(sanitizeFinite(row.state.rel_alt_m));
                    tel_query.addBindValue(sanitizeFinite(row.state.amsl_alt_m));
                    tel_query.addBindValue(sanitizeFinite(row.state.roll_deg));
                    tel_query.addBindValue(sanitizeFinite(row.state.pitch_deg));
                    tel_query.addBindValue(sanitizeFinite(row.state.yaw_deg));
                    tel_query.addBindValue(sanitizeFinite(row.state.groundspeed_mps));
                    tel_query.addBindValue(sanitizeFinite(row.state.climbrate_mps));
                    tel_query.addBindValue(sanitizeFinite(row.state.battery_v));
                    tel_query.addBindValue(row.state.battery_pct);
                    tel_query.addBindValue(static_cast<int>(row.state.gps_fix));
                    tel_query.addBindValue(static_cast<int>(row.state.satellites_visible));
                    tel_query.addBindValue(sanitizeFinite(row.state.gps_hdop));
                    tel_query.addBindValue(modeToString(row.state.custom_mode));
                    tel_query.addBindValue(row.state.armed ? 1 : 0);
                    if (!tel_query.exec()) {
                        ok = false;
                        break;
                    }
                }
            }
        }

        if (ok && !pending_logs_.empty()) {
            QSqlQuery log_query(db_);
            ok = log_query.prepare(QStringLiteral(
                "INSERT INTO statustext_logs (session_id, ts_ms, severity, text) "
                "VALUES (?, ?, ?, ?);"));

            if (ok) {
                for (const PendingStatusLogRow& row : pending_logs_) {
                    log_query.addBindValue(row.session_id);
                    log_query.addBindValue(row.ts_ms);
                    log_query.addBindValue(static_cast<int>(row.severity));
                    log_query.addBindValue(row.text);
                    if (!log_query.exec()) {
                        ok = false;
                        break;
                    }
                }
            }
        }

        if (ok) {
            committed = tx_query.exec(QStringLiteral("COMMIT;"));
        }
        if (!committed) {
            tx_query.exec(QStringLiteral("ROLLBACK;"));
        }
    }

    if (committed) {
        pending_telemetry_.clear();
        pending_logs_.clear();
    }
    return committed;
}

void SessionDatabase::endSession() {
    if (!is_open_ || active_session_id_ <= 0) {
        return;
    }

    flush();

    const qint64 ended_ms = QDateTime::currentMSecsSinceEpoch();
    {
        QSqlQuery query(db_);
        query.prepare(QStringLiteral("UPDATE sessions SET ended_at_ms = ? WHERE id = ?;"));
        query.addBindValue(ended_ms);
        query.addBindValue(active_session_id_);
        query.exec();
    }
    active_session_id_ = -1;
}

bool SessionDatabase::exportSessionCsv(qint64 session_id, const QString& csv_path,
                                       QString* error_out) {
    QSaveFile file;
    if (!prepareCsvExport(session_id, csv_path, file, error_out)) {
        return false;
    }

    if (!writeAllBytes(
            file,
            QByteArrayLiteral(
                "id,session_id,ts_ms,lat,lon,rel_alt_m,amsl_alt_m,roll_deg,pitch_deg,yaw_deg,"
                "groundspeed_mps,climbrate_mps,battery_v,battery_pct,gps_fix,sats,hdop,"
                "flight_mode,armed\n"),
            error_out)) {
        return false;
    }

    QSqlQuery query(db_);
    query.prepare(QStringLiteral(
        "SELECT id, session_id, ts_ms, lat, lon, rel_alt_m, amsl_alt_m, "
        "roll_deg, pitch_deg, yaw_deg, groundspeed_mps, climbrate_mps, "
        "battery_v, battery_pct, gps_fix, sats, hdop, flight_mode, armed "
        "FROM telemetry_samples WHERE session_id = ? ORDER BY id ASC;"));
    query.addBindValue(session_id);
    if (!query.exec()) {
        setError(error_out, query.lastError().text());
        file.cancelWriting();
        return false;
    }

    while (query.next()) {
        const QStringList cols{
            QString::number(query.value(0).toLongLong()),
            QString::number(query.value(1).toLongLong()),
            QString::number(query.value(2).toLongLong()),
            QString::number(query.value(3).toDouble(), 'f', 7),
            QString::number(query.value(4).toDouble(), 'f', 7),
            QString::number(query.value(5).toDouble(), 'g', 9),
            QString::number(query.value(6).toDouble(), 'g', 9),
            QString::number(query.value(7).toDouble(), 'g', 9),
            QString::number(query.value(8).toDouble(), 'g', 9),
            QString::number(query.value(9).toDouble(), 'g', 9),
            QString::number(query.value(10).toDouble(), 'g', 9),
            QString::number(query.value(11).toDouble(), 'g', 9),
            QString::number(query.value(12).toDouble(), 'g', 9),
            QString::number(query.value(13).toInt()),
            QString::number(query.value(14).toInt()),
            QString::number(query.value(15).toInt()),
            QString::number(query.value(16).toDouble(), 'g', 9),
            escapeCsvField(query.value(17).toString()),
            QString::number(query.value(18).toInt()),
        };
        const QByteArray line = (cols.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
        if (!writeAllBytes(file, line, error_out)) {
            return false;
        }
    }

    if (!file.commit()) {
        setError(error_out, file.errorString());
        return false;
    }
    return true;
}

bool SessionDatabase::exportStatusLogsCsv(qint64 session_id, const QString& csv_path,
                                          QString* error_out) {
    QSaveFile file;
    if (!prepareCsvExport(session_id, csv_path, file, error_out)) {
        return false;
    }

    if (!writeAllBytes(file, QByteArrayLiteral("id,session_id,ts_ms,severity,text\n"), error_out)) {
        return false;
    }

    QSqlQuery query(db_);
    query.prepare(QStringLiteral(
        "SELECT id, session_id, ts_ms, severity, text "
        "FROM statustext_logs WHERE session_id = ? ORDER BY id ASC;"));
    query.addBindValue(session_id);
    if (!query.exec()) {
        setError(error_out, query.lastError().text());
        file.cancelWriting();
        return false;
    }

    while (query.next()) {
        const QStringList cols{
            QString::number(query.value(0).toLongLong()),
            QString::number(query.value(1).toLongLong()),
            QString::number(query.value(2).toLongLong()),
            QString::number(query.value(3).toInt()),
            escapeCsvField(query.value(4).toString()),
        };
        const QByteArray line = (cols.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
        if (!writeAllBytes(file, line, error_out)) {
            return false;
        }
    }

    if (!file.commit()) {
        setError(error_out, file.errorString());
        return false;
    }
    return true;
}

int SessionDatabase::sessionCount() const {
    if (!is_open_) {
        return 0;
    }

    QSqlQuery query(db_);
    if (query.exec(QStringLiteral("SELECT COUNT(*) FROM sessions;")) && query.next()) {
        return query.value(0).toInt();
    }
    return 0;
}

QList<qint64> SessionDatabase::sessionIds() const {
    QList<qint64> ids;
    if (!is_open_) {
        return ids;
    }

    QSqlQuery query(db_);
    if (query.exec(QStringLiteral("SELECT id FROM sessions ORDER BY id ASC;"))) {
        while (query.next()) {
            ids.append(query.value(0).toLongLong());
        }
    }
    return ids;
}

qint64 SessionDatabase::activeSessionId() const noexcept {
    return active_session_id_;
}

QString SessionDatabase::escapeCsvField(const QString& value) {
    const bool needs_quotes = value.contains(QLatin1Char(',')) ||
                              value.contains(QLatin1Char('"')) ||
                              value.contains(QLatin1Char('\n')) ||
                              value.contains(QLatin1Char('\r'));
    if (!needs_quotes) {
        return value;
    }

    QString escaped = value;
    escaped.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QLatin1Char('"') + escaped + QLatin1Char('"');
}

bool SessionDatabase::sessionExists(qint64 session_id) const {
    if (!is_open_ || session_id <= 0) {
        return false;
    }

    QSqlQuery query(db_);
    query.prepare(QStringLiteral("SELECT 1 FROM sessions WHERE id = ? LIMIT 1;"));
    query.addBindValue(session_id);
    return query.exec() && query.next();
}

bool SessionDatabase::prepareCsvExport(qint64 session_id, const QString& csv_path,
                                       QSaveFile& out_file, QString* error_out) {
    if (!is_open_) {
        setError(error_out, QStringLiteral("Veritabanı açık değil."));
        return false;
    }

    if (!flush()) {
        setError(error_out, QStringLiteral("Tamponlanmış kayıtlar yazılamadı."));
        return false;
    }

    if (!sessionExists(session_id)) {
        setError(error_out, QStringLiteral("Oturum bulunamadı: %1").arg(session_id));
        return false;
    }

    const QDir dir = QFileInfo(csv_path).dir();
    if (!dir.exists() && !dir.mkpath(QStringLiteral("."))) {
        setError(error_out, QStringLiteral("CSV dizini oluşturulamadı."));
        return false;
    }

    out_file.setFileName(csv_path);
    if (!out_file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        setError(error_out, out_file.errorString());
        return false;
    }

    return true;
}

} // namespace sar::gcs
