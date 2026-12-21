#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSignalSpy>
#include <QSqlDatabase>
#include <QSqlQuery>
#include <QString>
#include <QStringList>
#include <QTemporaryDir>
#include <QtGlobal>

#include <gtest/gtest.h>

#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "sar_protocol/geo.hpp"

namespace {

using sar::gcs::GroundTruthPoint;
using sar::gcs::OperatorStatus;
using sar::gcs::SarDetectionRecord;
using sar::gcs::SarDetectionStore;
using sar::gcs::SarExperimentMetrics;
using sar::gcs::SarIngestionResult;
using sar::gcs::SarTarget;
using sar::gcs::VlmStatus;
using sar::geo::CameraIntrinsics;
using sar::geo::CameraMount;
using sar::geo::GeoPoint;
using sar::geo::MountFrame;
using sar::geo::NormalizedBbox;
using sar::geo::ProjectionMode;
using sar::geo::VehiclePose;
using sar::msg::DetectionAckStatus;
using sar::msg::DetectionEvent;
using sar::msg::PiHealth;
using sar::msg::VlmAssessment;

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

DetectionEvent makeBaseEvent(const std::string& uuid, double lat, double lon, double conf = 0.85) {
    DetectionEvent ev{};
    ev.event_uuid = uuid;
    ev.track_id = 7;
    ev.ts_capture_ms = 1'700'000'000'000LL;
    ev.ts_send_ms = 1'700'000'000'100LL;
    ev.vehicle_lat = lat;
    ev.vehicle_lon = lon;
    ev.rel_alt_m = 30.0;
    ev.yaw_deg = 45.0;
    ev.roll_deg = 1.5;
    ev.pitch_deg = -2.0;
    ev.target_lat = lat;
    ev.target_lon = lon;
    ev.camera_mount = CameraMount{-75.0, 0.0, 0.0, MountFrame::BodyFixed};
    ev.confidence = conf;
    ev.bbox_norm = NormalizedBbox{0.40, 0.40, 0.10, 0.20};
    ev.geo_mode = ProjectionMode::AttitudeCompensated;
    ev.model_name = "yolo11n_sar";
    return ev;
}

TEST(SarDetectionStoreTest, AcceptsValidDetectionSavesJpegAtomicallyAndClustersWithin5Meters) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("sessions/sar_detections.sqlite"));
    const QString captures_dir = temp_dir.filePath(QStringLiteral("captures"));

    const GeoPoint p1{40.905125, 29.277744};
    const auto p2_res = sar::geo::offsetMetersToGeo(p1, 3.0, 0.0); // 3.0 m <= 5.0 m
    ASSERT_TRUE(p2_res.ok());
    const auto p3_res = sar::geo::offsetMetersToGeo(p1, 15.0, 0.0); // 15.0 m > 5.0 m
    ASSERT_TRUE(p3_res.ok());
    const auto p4_res = sar::geo::offsetMetersToGeo(*p3_res.value, 2.5, 0.0); // 2.5 m from target 2
    ASSERT_TRUE(p4_res.ok());
    const auto p5_res = sar::geo::offsetMetersToGeo(*p3_res.value, 30.0, 0.0); // new target 3
    ASSERT_TRUE(p5_res.ok());

    ScopedMessageCapture capture;
    {
        SarDetectionStore store(db_path, captures_dir);
        ASSERT_TRUE(store.open());
        EXPECT_TRUE(store.isOpen());
        EXPECT_DOUBLE_EQ(store.deduplicationRadiusMeters(), 5.0);
        EXPECT_FALSE(store.setDeduplicationRadiusMeters(-0.1));
        EXPECT_FALSE(store.setDeduplicationRadiusMeters(std::numeric_limits<double>::quiet_NaN()));
        EXPECT_DOUBLE_EQ(store.deduplicationRadiusMeters(), 5.0);

        QSignalSpy added_spy(&store, &SarDetectionStore::targetAdded);
        QSignalSpy updated_spy(&store, &SarDetectionStore::targetUpdated);
        QSignalSpy det_spy(&store, &SarDetectionStore::detectionAdded);

        const QByteArray jpg1 = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "fake-jpeg-1" "\xFF\xD9");
        DetectionEvent ev1 = makeBaseEvent("evt-001", p1.lat_deg, p1.lon_deg, 0.78);
        ev1.jpeg_size = static_cast<std::uint32_t>(jpg1.size());
        ev1.payload_sha256 = QString::fromLatin1(
            QCryptographicHash::hash(jpg1, QCryptographicHash::Sha256).toHex()).toStdString();

        const SarIngestionResult r1 = store.ingestDetection(ev1, jpg1, ev1.ts_capture_ms + 250, 42);
        EXPECT_EQ(r1.ack.status, DetectionAckStatus::Accepted);
        EXPECT_TRUE(r1.target_created);
        EXPECT_FALSE(r1.target_updated);
        EXPECT_EQ(r1.target_id, 1U);
        ASSERT_FALSE(r1.saved_image_path.isEmpty());
        EXPECT_TRUE(QFileInfo::exists(r1.saved_image_path));
        {
            QFile f(r1.saved_image_path);
            ASSERT_TRUE(f.open(QIODevice::ReadOnly));
            EXPECT_EQ(f.readAll(), jpg1);
        }
        EXPECT_EQ(added_spy.count(), 1);
        EXPECT_EQ(updated_spy.count(), 0);
        EXPECT_EQ(det_spy.count(), 1);

        // Second detection within 5 m with higher confidence updates existing target 1 coordinates
        const QByteArray jpg2 = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "fake-jpeg-2" "\xFF\xD9");
        DetectionEvent ev2 = makeBaseEvent("evt-002", p2_res.value->lat_deg, p2_res.value->lon_deg, 0.92);
        const SarIngestionResult r2 = store.ingestDetection(ev2, jpg2, ev2.ts_capture_ms + 300, 42);
        EXPECT_EQ(r2.ack.status, DetectionAckStatus::Accepted);
        EXPECT_FALSE(r2.target_created);
        EXPECT_TRUE(r2.target_updated);
        EXPECT_EQ(r2.target_id, 1U);
        EXPECT_EQ(added_spy.count(), 1);
        EXPECT_EQ(updated_spy.count(), 1);
        EXPECT_EQ(det_spy.count(), 2);

        const auto t1 = store.targetById(1);
        ASSERT_TRUE(t1.has_value());
        EXPECT_EQ(t1->observation_count, 2);
        EXPECT_DOUBLE_EQ(t1->best_confidence, 0.92);
        EXPECT_EQ(t1->best_event_uuid, QStringLiteral("evt-002"));
        EXPECT_NEAR(t1->lat_deg, p2_res.value->lat_deg, 1e-7);
        EXPECT_NEAR(t1->lon_deg, p2_res.value->lon_deg, 1e-7);

        // Third detection > 5 m creates target 2
        DetectionEvent ev3 = makeBaseEvent("evt-003", p3_res.value->lat_deg, p3_res.value->lon_deg, 0.81);
        const SarIngestionResult r3 = store.ingestDetection(ev3, QByteArray(), ev3.ts_capture_ms + 150, 42);
        EXPECT_EQ(r3.ack.status, DetectionAckStatus::Accepted);
        EXPECT_TRUE(r3.target_created);
        EXPECT_EQ(r3.target_id, 2U);
        EXPECT_TRUE(r3.saved_image_path.isEmpty());

        const auto d2 = store.detectionByUuid(QStringLiteral("evt-002"));
        ASSERT_TRUE(d2.has_value());
        EXPECT_TRUE(d2->is_duplicate_cluster);
        EXPECT_EQ(d2->session_id, 42);
        EXPECT_EQ(d2->latency_ms, 300);

        store.close();
        EXPECT_FALSE(store.isOpen());
    }

    // Re-open existing DB: verify WAL mode and restart-safe dedup re-seeding
    {
        QSqlDatabase check_db = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), QStringLiteral("sar_wal_chk"));
        check_db.setDatabaseName(db_path);
        ASSERT_TRUE(check_db.open());
        {
            QSqlQuery q(check_db);
            ASSERT_TRUE(q.exec(QStringLiteral("PRAGMA journal_mode;")));
            ASSERT_TRUE(q.next());
            EXPECT_EQ(q.value(0).toString().toLower(), QStringLiteral("wal"));
        }
        check_db.close();
    }
    QSqlDatabase::removeDatabase(QStringLiteral("sar_wal_chk"));

    {
        SarDetectionStore reopened(db_path, captures_dir);
        ASSERT_TRUE(reopened.open());
        EXPECT_EQ(reopened.targets().size(), 2);

        // Should cluster with existing target_id == 2 from prior session
        DetectionEvent ev4 = makeBaseEvent("evt-004", p4_res.value->lat_deg, p4_res.value->lon_deg, 0.70);
        const SarIngestionResult r4 = reopened.ingestDetection(ev4, QByteArray(), ev4.ts_capture_ms + 100);
        EXPECT_EQ(r4.ack.status, DetectionAckStatus::Accepted);
        EXPECT_FALSE(r4.target_created);
        EXPECT_TRUE(r4.target_updated);
        EXPECT_EQ(r4.target_id, 2U);

        // New far detection must receive target_id == 3 (never colliding back to 1)
        DetectionEvent ev5 = makeBaseEvent("evt-005", p5_res.value->lat_deg, p5_res.value->lon_deg, 0.88);
        const SarIngestionResult r5 = reopened.ingestDetection(ev5, QByteArray(), ev5.ts_capture_ms + 100);
        EXPECT_EQ(r5.ack.status, DetectionAckStatus::Accepted);
        EXPECT_TRUE(r5.target_created);
        EXPECT_EQ(r5.target_id, 3U);

        reopened.close();
    }

    for (const QString& msg : capture.messages) {
        EXPECT_FALSE(msg.contains(QStringLiteral("removeDatabase"), Qt::CaseInsensitive))
            << msg.toStdString();
        EXPECT_FALSE(msg.contains(QStringLiteral("still in use"), Qt::CaseInsensitive))
            << msg.toStdString();
    }
    EXPECT_TRUE(capture.messages.empty());
}

TEST(SarDetectionStoreTest, EnforcesAtomicIdempotencyForDuplicateAndConflictingPayloads) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString captures_dir = temp_dir.filePath(QStringLiteral("captures"));

    SarDetectionStore store(QStringLiteral(":memory:"), captures_dir);
    ASSERT_TRUE(store.open());

    QSignalSpy added_spy(&store, &SarDetectionStore::targetAdded);
    QSignalSpy updated_spy(&store, &SarDetectionStore::targetUpdated);
    QSignalSpy det_spy(&store, &SarDetectionStore::detectionAdded);

    const QByteArray jpg_a = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "payload-A" "\xFF\xD9");
    const QString sha_a = QString::fromLatin1(
        QCryptographicHash::hash(jpg_a, QCryptographicHash::Sha256).toHex());

    DetectionEvent ev = makeBaseEvent("550e8400-e29b-41d4-a716-446655440000", 40.9051, 29.2777, 0.88);
    ev.payload_sha256 = sha_a.toStdString();

    const SarIngestionResult r1 = store.ingestDetection(ev, jpg_a, ev.ts_capture_ms + 120);
    EXPECT_EQ(r1.ack.status, DetectionAckStatus::Accepted);
    EXPECT_EQ(r1.target_id, 1U);
    EXPECT_EQ(added_spy.count(), 1);
    EXPECT_EQ(det_spy.count(), 1);

    // Duplicate retry (with uppercase SHA hex to test case-insensitive match)
    DetectionEvent ev_dup = ev;
    ev_dup.payload_sha256 = sha_a.toUpper().toStdString();
    const SarIngestionResult r2 = store.ingestDetection(ev_dup, jpg_a, ev.ts_capture_ms + 500);
    EXPECT_EQ(r2.ack.status, DetectionAckStatus::DuplicateAck);
    EXPECT_EQ(r2.target_id, 1U);
    EXPECT_FALSE(r2.target_created);
    EXPECT_FALSE(r2.target_updated);
    EXPECT_EQ(added_spy.count(), 1);
    EXPECT_EQ(updated_spy.count(), 0);
    EXPECT_EQ(det_spy.count(), 1);

    // Same UUID with conflicting payload -> Rejected + IDEMPOTENCY_CONFLICT
    const QByteArray jpg_b = QByteArrayLiteral("\xFF\xD8\xFF\xE0" "payload-B" "\xFF\xD9");
    DetectionEvent ev_conflict = ev;
    ev_conflict.payload_sha256 = QString::fromLatin1(
        QCryptographicHash::hash(jpg_b, QCryptographicHash::Sha256).toHex()).toStdString();
    const SarIngestionResult r3 = store.ingestDetection(ev_conflict, jpg_b, ev.ts_capture_ms + 600);
    EXPECT_EQ(r3.ack.status, DetectionAckStatus::Rejected);
    EXPECT_EQ(r3.ack.error_code, "IDEMPOTENCY_CONFLICT");
    EXPECT_EQ(store.allDetections().size(), 1);
    EXPECT_EQ(store.targetById(1)->observation_count, 1);

    // Empty payload idempotency
    DetectionEvent ev_no_img = makeBaseEvent("uuid-no-img", 40.9100, 29.2800, 0.65);
    const SarIngestionResult r_no1 = store.ingestDetection(ev_no_img, QByteArray(), ev_no_img.ts_capture_ms + 50);
    EXPECT_EQ(r_no1.ack.status, DetectionAckStatus::Accepted);
    const SarIngestionResult r_no2 = store.ingestDetection(ev_no_img, QByteArray(), ev_no_img.ts_capture_ms + 90);
    EXPECT_EQ(r_no2.ack.status, DetectionAckStatus::DuplicateAck);
    EXPECT_EQ(r_no2.target_id, r_no1.target_id);

    DetectionEvent ev_no_img_diff = ev_no_img;
    ev_no_img_diff.vehicle_lat = 40.9200;
    const SarIngestionResult r_no3 = store.ingestDetection(ev_no_img_diff, QByteArray(), ev_no_img.ts_capture_ms + 110);
    EXPECT_EQ(r_no3.ack.status, DetectionAckStatus::Rejected);
    EXPECT_EQ(r_no3.ack.error_code, "IDEMPOTENCY_CONFLICT");

    // Path traversal & unsafe UUID rejection
    for (const std::string& bad_uuid : {
             std::string("../../evil"),
             std::string("..\\evil"),
             std::string("sub/file"),
             std::string(".."),
             std::string(""),
             std::string("   "),
         }) {
        DetectionEvent bad_ev = makeBaseEvent(bad_uuid, 40.9051, 29.2777);
        const SarIngestionResult bad_res = store.ingestDetection(bad_ev, jpg_a, bad_ev.ts_capture_ms + 50);
        EXPECT_EQ(bad_res.ack.status, DetectionAckStatus::Rejected) << bad_uuid;
        EXPECT_EQ(bad_res.ack.error_code, "INVALID_EVENT_UUID") << bad_uuid;
    }
    EXPECT_FALSE(QFileInfo::exists(temp_dir.filePath(QStringLiteral("evil.jpg"))));

    // Invalid coordinates rejection
    DetectionEvent bad_coord = makeBaseEvent("valid-uuid-bad-coord", 95.0, 29.2777);
    bad_coord.target_lat.reset();
    bad_coord.target_lon.reset();
    const SarIngestionResult bad_coord_res = store.ingestDetection(bad_coord, QByteArray(), bad_coord.ts_capture_ms + 50);
    EXPECT_EQ(bad_coord_res.ack.status, DetectionAckStatus::Rejected);

    // JPEG I/O failure rolls back SQLite transaction & keeps target_id counter clean
    const QString blocker_file = temp_dir.filePath(QStringLiteral("not_a_dir"));
    {
        QFile f(blocker_file);
        ASSERT_TRUE(f.open(QIODevice::WriteOnly));
        f.write("block");
    }
    SarDetectionStore rollback_store(QStringLiteral(":memory:"), blocker_file);
    ASSERT_TRUE(rollback_store.open());
    QSignalSpy rb_added_spy(&rollback_store, &SarDetectionStore::targetAdded);
    const SarIngestionResult rb_res = rollback_store.ingestDetection(
        makeBaseEvent("io-fail-1", 40.9051, 29.2777), jpg_a, 1'700'000'000'100LL);
    EXPECT_EQ(rb_res.ack.status, DetectionAckStatus::Rejected);
    EXPECT_EQ(rb_res.ack.error_code, "IO_ERROR");
    EXPECT_TRUE(rollback_store.targets().isEmpty());
    EXPECT_TRUE(rollback_store.allDetections().isEmpty());
    EXPECT_EQ(rb_added_spy.count(), 0);
    // Subsequent valid ingestion still gets target_id == 1
    const SarIngestionResult ok_after_rb = rollback_store.ingestDetection(
        makeBaseEvent("io-ok-2", 40.9051, 29.2777), QByteArray(), 1'700'000'000'200LL);
    EXPECT_EQ(ok_after_rb.ack.status, DetectionAckStatus::Accepted);
    EXPECT_EQ(ok_after_rb.target_id, 1U);
    rollback_store.close();

    store.close();
}

TEST(SarDetectionStoreTest, ProjectsGcsCoordinatesOrFallsBackToVehicleGpsOnHorizonRay) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    SarDetectionStore store(QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    // Apply +1000 ms clock offset (pi_ts + 1000 == gcs_ts)
    store.setClockOffsetMs(1000);
    ASSERT_TRUE(store.clockOffsetMs().has_value());
    EXPECT_EQ(*store.clockOffsetMs(), 1000);

    // 1. Omitted target_lat/lon -> GCS projects using sar::geo::projectPixelToGround
    DetectionEvent proj_ev = makeBaseEvent("proj-001", 40.905125, 29.277744, 0.83);
    proj_ev.target_lat.reset();
    proj_ev.target_lon.reset();
    proj_ev.camera_mount = CameraMount{-80.0, 0.0, 0.0, MountFrame::BodyFixed};
    proj_ev.bbox_norm = NormalizedBbox{0.45, 0.45, 0.10, 0.10};

    const VehiclePose expected_pose{
        proj_ev.vehicle_lat, proj_ev.vehicle_lon, proj_ev.rel_alt_m,
        proj_ev.yaw_deg, proj_ev.roll_deg, proj_ev.pitch_deg};
    const CameraIntrinsics intrinsics{};
    const auto expected_pt = sar::geo::projectPixelToGround(
        expected_pose, intrinsics, proj_ev.camera_mount,
        sar::geo::bboxGroundPixel(proj_ev.bbox_norm, intrinsics), proj_ev.geo_mode);
    ASSERT_TRUE(expected_pt.ok());

    const SarIngestionResult proj_res = store.ingestDetection(
        proj_ev, QByteArray(), proj_ev.ts_capture_ms + 1450);
    EXPECT_EQ(proj_res.ack.status, DetectionAckStatus::Accepted);

    const auto rec_proj = store.detectionByUuid(QStringLiteral("proj-001"));
    ASSERT_TRUE(rec_proj.has_value());
    EXPECT_EQ(rec_proj->geo_source, QStringLiteral("gcs_projected"));
    EXPECT_NEAR(rec_proj->target_lat, expected_pt.value->lat_deg, 1e-8);
    EXPECT_NEAR(rec_proj->target_lon, expected_pt.value->lon_deg, 1e-8);
    EXPECT_EQ(rec_proj->latency_ms, 450); // gcs_rx - (ts_capture + 1000)

    // 2. RayAboveHorizon -> non-fatal vehicle GPS fallback + negative latency clamp to 0
    DetectionEvent horizon_ev = makeBaseEvent("proj-horizon", 40.910000, 29.285000, 0.77);
    horizon_ev.target_lat.reset();
    horizon_ev.target_lon.reset();
    horizon_ev.camera_mount = CameraMount{30.0, 0.0, 0.0, MountFrame::BodyFixed}; // points above horizon

    const SarIngestionResult fallback_res = store.ingestDetection(
        horizon_ev, QByteArray(), horizon_ev.ts_capture_ms + 200); // 200 < offset 1000 -> clamp to 0
    EXPECT_EQ(fallback_res.ack.status, DetectionAckStatus::Accepted);

    const auto rec_fb = store.detectionByUuid(QStringLiteral("proj-horizon"));
    ASSERT_TRUE(rec_fb.has_value());
    EXPECT_EQ(rec_fb->geo_source, QStringLiteral("vehicle_fallback"));
    EXPECT_DOUBLE_EQ(rec_fb->target_lat, horizon_ev.vehicle_lat);
    EXPECT_DOUBLE_EQ(rec_fb->target_lon, horizon_ev.vehicle_lon);
    EXPECT_EQ(rec_fb->latency_ms, 0);

    store.close();
}

TEST(SarDetectionStoreTest, TracksOperatorVlmUpdatesGroundTruthMetricsAndExportsRfc4180Csv) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    SarDetectionStore store(QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    QSignalSpy updated_spy(&store, &SarDetectionStore::targetUpdated);
    QSignalSpy gt_spy(&store, &SarDetectionStore::groundTruthChanged);
    QSignalSpy health_spy(&store, &SarDetectionStore::piHealthLogged);

    const GeoPoint gt1_pt{40.905125, 29.277744};
    const GeoPoint gt2_pt{40.906125, 29.278744};
    const auto t1_pt = sar::geo::offsetMetersToGeo(gt1_pt, 3.0, 0.0); // 3.0 m error
    const auto t2_pt = sar::geo::offsetMetersToGeo(gt2_pt, 0.0, 5.0); // 5.0 m error
    const auto fp_pt = sar::geo::offsetMetersToGeo(gt2_pt, 100.0, 0.0); // false positive far away
    ASSERT_TRUE(t1_pt.ok() && t2_pt.ok() && fp_pt.ok());

    const qint64 gt1_id = store.addGroundTruth(
        QStringLiteral("GT-1"), gt1_pt.lat_deg, gt1_pt.lon_deg, QStringLiteral("=SUM(A1:A2)"));
    const qint64 gt2_id = store.addGroundTruth(
        QStringLiteral("GT-2"), gt2_pt.lat_deg, gt2_pt.lon_deg, QStringLiteral("normal note"));
    const qint64 gt_tmp = store.addGroundTruth(QStringLiteral("GT-TMP"), 40.9, 29.2);
    ASSERT_GT(gt1_id, 0);
    ASSERT_GT(gt2_id, 0);
    ASSERT_GT(gt_tmp, 0);
    EXPECT_TRUE(store.removeGroundTruth(gt_tmp));
    EXPECT_FALSE(store.removeGroundTruth(999999));
    EXPECT_EQ(store.groundTruthPoints().size(), 2);
    EXPECT_EQ(gt_spy.count(), 4);

    // Target 1 (Confirmed, 2 observations via 5 m dedup)
    const auto r1 = store.ingestDetection(
        makeBaseEvent("m-1", t1_pt.value->lat_deg, t1_pt.value->lon_deg, 0.80),
        QByteArray(), 1'700'000'000'100LL);
    const auto t1_dup_pt = sar::geo::offsetMetersToGeo(*t1_pt.value, 0.5, 0.0);
    ASSERT_TRUE(t1_dup_pt.ok());
    const auto r1_dup = store.ingestDetection(
        makeBaseEvent("m-1b", t1_dup_pt.value->lat_deg, t1_dup_pt.value->lon_deg, 0.70),
        QByteArray(), 1'700'000'000'200LL);
    EXPECT_EQ(r1_dup.target_id, r1.target_id);
    EXPECT_EQ(store.detectionsForTarget(r1.target_id).size(), 2);

    // N == 1 matched target gives stddev_pos_error_m == 0.0
    const SarExperimentMetrics m_single = store.computeMetrics();
    EXPECT_EQ(m_single.gt_matched_count, 1);
    EXPECT_DOUBLE_EQ(m_single.stddev_pos_error_m, 0.0);

    // Target 2 (Pending)
    const auto r2 = store.ingestDetection(
        makeBaseEvent("m-2", t2_pt.value->lat_deg, t2_pt.value->lon_deg, 0.90),
        QByteArray(), 1'700'000'000'300LL);

    // Target 3 (FalsePositive -> excluded from GT positional metrics)
    const auto r3 = store.ingestDetection(
        makeBaseEvent("m-3", fp_pt.value->lat_deg, fp_pt.value->lon_deg, 0.60),
        QByteArray(), 1'700'000'000'400LL);

    EXPECT_TRUE(store.updateOperatorStatus(
        r1.target_id, OperatorStatus::Confirmed,
        QStringLiteral("=cmd|' /C calc'!A0, \"verified\"\nline2")));
    EXPECT_TRUE(store.updateOperatorStatus(
        r3.target_id, OperatorStatus::FalsePositive, QStringLiteral("-dummy")));
    EXPECT_FALSE(store.updateOperatorStatus(9999, OperatorStatus::Confirmed, QString()));

    VlmAssessment vlm{};
    vlm.pozisyon = "yatiyor";
    vlm.hareket_ipucu = "yok";
    vlm.gorunur_yaralanma = "belirsiz";
    vlm.yaralanma_notu = "net degil";
    vlm.cevre_enkaz = "moloz ve toprak";
    vlm.ozet = "Yerde hareketsiz kisi";
    vlm.tibbi_tani_degildir = true;
    EXPECT_TRUE(store.updateTargetVlmResult(r1.target_id, VlmStatus::Completed, vlm));

    VlmAssessment bad_vlm = vlm;
    bad_vlm.tibbi_tani_degildir = false;
    EXPECT_FALSE(store.updateTargetVlmResult(r1.target_id, VlmStatus::Completed, bad_vlm));

    const auto loaded_t1 = store.targetById(r1.target_id);
    ASSERT_TRUE(loaded_t1.has_value());
    EXPECT_EQ(loaded_t1->operator_status, OperatorStatus::Confirmed);
    EXPECT_EQ(loaded_t1->vlm_status, VlmStatus::Completed);
    EXPECT_TRUE(loaded_t1->has_vlm_assessment);
    EXPECT_EQ(loaded_t1->vlm_assessment.pozisyon, "yatiyor");
    EXPECT_GE(updated_spy.count(), 3);

    PiHealth h1{};
    h1.ts_ms = 1'700'000'001'000LL;
    h1.fps = 24.0;
    h1.cpu_temp_c = 58.5;
    h1.cpu_load_pct = 45.0;
    h1.mem_pct = 60.0;
    h1.unsynced_count = 0;
    h1.wifi_rssi_dbm = -65;
    h1.camera_ok = true;
    h1.mavlink_ok = true;
    h1.active_model = "yolo11n";
    h1.dedup_radius_m = 5.0;
    store.logPiHealth(h1, h1.ts_ms + 20);

    PiHealth h2 = h1;
    h2.ts_ms += 1000;
    h2.fps = 26.0;
    store.logPiHealth(h2, h2.ts_ms + 20);

    EXPECT_EQ(health_spy.count(), 2);
    ASSERT_TRUE(store.latestPiHealth().has_value());
    EXPECT_DOUBLE_EQ(store.latestPiHealth()->fps, 26.0);
    EXPECT_EQ(store.piHealthHistory().size(), 2);

    const SarExperimentMetrics m = store.computeMetrics();
    EXPECT_EQ(m.total_detections, 4);
    EXPECT_EQ(m.total_targets, 3);
    EXPECT_EQ(m.confirmed_targets, 1);
    EXPECT_EQ(m.false_positive_targets, 1);
    EXPECT_EQ(m.pending_targets, 1);
    EXPECT_EQ(m.duplicate_clusters, 1);
    EXPECT_DOUBLE_EQ(m.duplicate_pin_ratio_pct, 25.0);
    EXPECT_DOUBLE_EQ(m.mean_latency_ms, 250.0);
    EXPECT_DOUBLE_EQ(m.max_latency_ms, 400.0);
    EXPECT_DOUBLE_EQ(m.mean_pi_fps, 25.0);
    EXPECT_EQ(m.gt_matched_count, 2);
    EXPECT_NEAR(m.mean_pos_error_m, 4.0, 0.15);
    EXPECT_NEAR(m.stddev_pos_error_m, std::sqrt(2.0), 0.15);
    EXPECT_NEAR(m.max_pos_error_m, 5.0, 0.15);

    const QString export_dir = temp_dir.filePath(QStringLiteral("csv_bundle"));
    QString err;
    ASSERT_TRUE(store.exportExperimentCsvBundle(export_dir, &err)) << err.toStdString();

    for (const QString& fname : {
             QStringLiteral("sar_detections.csv"),
             QStringLiteral("sar_gt_errors.csv"),
             QStringLiteral("sar_pi_health.csv"),
             QStringLiteral("sar_kpi_summary.csv"),
         }) {
        const QString full_path = QDir(export_dir).filePath(fname);
        EXPECT_TRUE(QFileInfo::exists(full_path)) << fname.toStdString();
        EXPECT_GT(QFileInfo(full_path).size(), 0) << fname.toStdString();
    }

    // Check formula-injection protection & RFC-4180 quoting in sar_gt_errors.csv
    {
        QFile f(QDir(export_dir).filePath(QStringLiteral("sar_gt_errors.csv")));
        ASSERT_TRUE(f.open(QIODevice::ReadOnly | QIODevice::Text));
        const QString text = QString::fromUtf8(f.readAll());
        EXPECT_TRUE(text.contains(QStringLiteral("\"'=cmd|' /C calc'!A0, \"\"verified\"\"\nline2\"")))
            << text.toStdString();
        EXPECT_TRUE(text.contains(QStringLiteral("'=SUM(A1:A2)")))
            << text.toStdString();
    }

    // Numeric negative RSSI must remain numeric (not formula-prefixed)
    {
        QFile f(QDir(export_dir).filePath(QStringLiteral("sar_pi_health.csv")));
        ASSERT_TRUE(f.open(QIODevice::ReadOnly | QIODevice::Text));
        const QString text = QString::fromUtf8(f.readAll());
        EXPECT_TRUE(text.contains(QStringLiteral(",-65,"))) << text.toStdString();
        EXPECT_FALSE(text.contains(QStringLiteral(",'-65,"))) << text.toStdString();
    }

    // Check summary contains metrics
    {
        QFile f(QDir(export_dir).filePath(QStringLiteral("sar_kpi_summary.csv")));
        ASSERT_TRUE(f.open(QIODevice::ReadOnly | QIODevice::Text));
        const QString text = QString::fromUtf8(f.readAll());
        EXPECT_TRUE(text.contains(QStringLiteral("gt_matched_count,2")));
        EXPECT_TRUE(text.contains(QStringLiteral("duplicate_pin_ratio_pct,25")));
    }

    store.close();
}

} // namespace
