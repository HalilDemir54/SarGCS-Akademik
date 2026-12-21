#include <vector>

#include <gtest/gtest.h>

#include <QFile>
#include <QSqlDatabase>
#include <QSqlQuery>
#include <QString>
#include <QTemporaryDir>
#include <QTest>
#include <QtGlobal>

#include "core/storage/session_database.hpp"

namespace {

using sar::gcs::ArduCopterMode;
using sar::gcs::GpsFixType;
using sar::gcs::SessionDatabase;
using sar::gcs::StatusLogEntry;
using sar::gcs::VehicleState;

struct ScopedMessageCapture {
    inline static std::vector<QString>* s_messages = nullptr;
    QtMessageHandler previous{nullptr};
    std::vector<QString> messages;

    ScopedMessageCapture() {
        s_messages = &messages;
        previous = qInstallMessageHandler(&ScopedMessageCapture::handler);
    }

    ~ScopedMessageCapture() {
        qInstallMessageHandler(previous);
        s_messages = nullptr;
    }

    static void handler(QtMsgType type, const QMessageLogContext&, const QString& msg) {
        if (type == QtWarningMsg || type == QtCriticalMsg || type == QtFatalMsg) {
            if (s_messages != nullptr) {
                s_messages->push_back(msg);
            }
        }
    }
};

TEST(SessionDatabaseTest, RepeatedOpenCloseEmitsZeroRemoveDatabaseWarnings) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("nested/sar_gcs_sessions.sqlite"));

    ScopedMessageCapture capture;
    {
        SessionDatabase db(db_path);
        ASSERT_TRUE(db.open());
        EXPECT_TRUE(db.isOpen());
        db.close();
        EXPECT_FALSE(db.isOpen());

        ASSERT_TRUE(db.open());
        EXPECT_TRUE(db.isOpen());
        db.close();
    }

    // Verify WAL mode and schema_version == 1 cleanly without leaking connection warnings
    const QString check_conn = QStringLiteral("session_db_test_verify_wal");
    {
        QSqlDatabase check_db = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), check_conn);
        check_db.setDatabaseName(db_path);
        ASSERT_TRUE(check_db.open());
        {
            QSqlQuery q(check_db);
            ASSERT_TRUE(q.exec(QStringLiteral("PRAGMA journal_mode;")));
            ASSERT_TRUE(q.next());
            EXPECT_EQ(q.value(0).toString().toLower(), QStringLiteral("wal"));
        }
        {
            QSqlQuery q(check_db);
            ASSERT_TRUE(q.exec(QStringLiteral("SELECT version FROM schema_version;")));
            ASSERT_TRUE(q.next());
            EXPECT_EQ(q.value(0).toInt(), 1);
        }
        check_db.close();
    }
    QSqlDatabase::removeDatabase(check_conn);

    for (const QString& msg : capture.messages) {
        EXPECT_FALSE(msg.contains(QStringLiteral("removeDatabase"), Qt::CaseInsensitive))
            << msg.toStdString();
        EXPECT_FALSE(msg.contains(QStringLiteral("still in use"), Qt::CaseInsensitive))
            << msg.toStdString();
    }
    EXPECT_TRUE(capture.messages.empty());
}

TEST(SessionDatabaseTest, FlushesBufferedTelemetryOnCloseAndExportsRfc4180Csv) {
    EXPECT_EQ(SessionDatabase::escapeCsvField(QStringLiteral("STABILIZE")),
              QStringLiteral("STABILIZE"));
    EXPECT_EQ(SessionDatabase::escapeCsvField(QStringLiteral("a,b")),
              QStringLiteral("\"a,b\""));
    EXPECT_EQ(SessionDatabase::escapeCsvField(QStringLiteral("say \"hi\"")),
              QStringLiteral("\"say \"\"hi\"\"\""));
    EXPECT_EQ(SessionDatabase::escapeCsvField(QStringLiteral("line1\nline2")),
              QStringLiteral("\"line1\nline2\""));
    EXPECT_EQ(SessionDatabase::escapeCsvField(QStringLiteral("MODE, \"TEST\", line2")),
              QStringLiteral("\"MODE, \"\"TEST\"\", line2\""));

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("sessions.sqlite"));

    qint64 session_id = -1;
    {
        SessionDatabase db(db_path);
        ASSERT_TRUE(db.open());

        session_id = db.startSession(QStringLiteral("UDP 0.0.0.0:14550"),
                                     QStringLiteral("SAR session test"));
        ASSERT_GT(session_id, 0);
        EXPECT_EQ(db.activeSessionId(), session_id);

        VehicleState s1{};
        s1.position = {40.905125, 29.277744};
        s1.rel_alt_m = 25.5;
        s1.amsl_alt_m = 125.5;
        s1.roll_deg = 1.2;
        s1.pitch_deg = -2.3;
        s1.yaw_deg = 180.0;
        s1.groundspeed_mps = 6.5;
        s1.climbrate_mps = 0.4;
        s1.battery_v = 16.1;
        s1.battery_pct = 88;
        s1.gps_fix = GpsFixType::Fix3D;
        s1.satellites_visible = 14;
        s1.gps_hdop = 0.75;
        s1.custom_mode = 6;
        s1.flight_mode = ArduCopterMode::Rtl;
        s1.armed = true;

        VehicleState s2 = s1;
        s2.position = {40.905200, 29.277800};
        s2.rel_alt_m = 30.0;
        s2.custom_mode = 5;
        s2.flight_mode = ArduCopterMode::Loiter;
        s2.armed = false;

        db.enqueueTelemetry(1000, s1);
        db.enqueueTelemetry(1200, s2);
        db.logStatusText(StatusLogEntry{1100, 4, QStringLiteral("MODE, \"TEST\", line2")});

        // Immediately close without waiting for the 200 ms flush timer
        db.close();
        EXPECT_EQ(db.activeSessionId(), -1);
    }

    SessionDatabase reopened(db_path);
    ASSERT_TRUE(reopened.open());
    EXPECT_EQ(reopened.sessionCount(), 1);
    const QList<qint64> ids = reopened.sessionIds();
    ASSERT_EQ(ids.size(), 1);
    EXPECT_EQ(ids.first(), session_id);

    const QString tel_csv = temp_dir.filePath(QStringLiteral("telemetry.csv"));
    const QString log_csv = temp_dir.filePath(QStringLiteral("status_logs.csv"));
    QString err;

    ASSERT_TRUE(reopened.exportSessionCsv(session_id, tel_csv, &err)) << err.toStdString();
    ASSERT_TRUE(reopened.exportStatusLogsCsv(session_id, log_csv, &err)) << err.toStdString();

    QFile tel_file(tel_csv);
    ASSERT_TRUE(tel_file.open(QIODevice::ReadOnly | QIODevice::Text));
    const QString tel_content = QString::fromUtf8(tel_file.readAll());
    const QStringList tel_lines = tel_content.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
    ASSERT_EQ(tel_lines.size(), 3); // header + 2 rows
    EXPECT_TRUE(tel_lines[0].startsWith(QStringLiteral("id,session_id,ts_ms,lat,lon,")));
    EXPECT_TRUE(tel_lines[1].contains(QStringLiteral("40.905125")));
    EXPECT_TRUE(tel_lines[1].contains(QStringLiteral("RTL")));
    EXPECT_TRUE(tel_lines[2].contains(QStringLiteral("LOITER")));

    QFile log_file(log_csv);
    ASSERT_TRUE(log_file.open(QIODevice::ReadOnly | QIODevice::Text));
    const QString log_content = QString::fromUtf8(log_file.readAll());
    const QStringList log_lines = log_content.split(QLatin1Char('\n'), Qt::SkipEmptyParts);
    ASSERT_EQ(log_lines.size(), 2); // header + 1 row
    EXPECT_EQ(log_lines[0], QStringLiteral("id,session_id,ts_ms,severity,text"));
    EXPECT_TRUE(log_lines[1].contains(QStringLiteral("\"MODE, \"\"TEST\"\", line2\"")));

    // Invalid session id must fail cleanly with error message
    QString missing_err;
    EXPECT_FALSE(reopened.exportSessionCsv(999999, tel_csv, &missing_err));
    EXPECT_FALSE(missing_err.isEmpty());

    reopened.close();
}

TEST(SessionDatabaseTest, AutoFlushesOnTimerInterval) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("timer_flush.sqlite"));

    SessionDatabase db(db_path);
    db.setFlushIntervalMs(20);
    ASSERT_TRUE(db.open());

    const qint64 session_id = db.startSession(QStringLiteral("TCP 127.0.0.1:5760"));
    ASSERT_GT(session_id, 0);

    VehicleState state{};
    state.position = {40.905125, 29.277744};
    state.custom_mode = 4; // GUIDED
    db.enqueueTelemetry(4242, state);

    QTest::qWait(80);

    // Query using a separate WAL reader connection before close() to prove timer flushed to SQLite
    const QString reader_conn = QStringLiteral("session_db_timer_reader");
    {
        QSqlDatabase reader = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), reader_conn);
        reader.setDatabaseName(db_path);
        ASSERT_TRUE(reader.open());
        {
            QSqlQuery q(reader);
            q.prepare(QStringLiteral("SELECT COUNT(*) FROM telemetry_samples WHERE session_id = ?;"));
            q.addBindValue(session_id);
            ASSERT_TRUE(q.exec());
            ASSERT_TRUE(q.next());
            EXPECT_EQ(q.value(0).toInt(), 1);
        }
        reader.close();
    }
    QSqlDatabase::removeDatabase(reader_conn);

    db.close();
}

} // namespace
