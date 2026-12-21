#include "core/sar/sar_detection_store.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaType>
#include <QSaveFile>
#include <QSqlError>
#include <QSqlQuery>
#include <QStringList>
#include <QVariant>

#include "sar_protocol/messages.hpp"

namespace sar::gcs {

namespace {

std::atomic<quint64> g_sar_store_conn_seq{0};

constexpr int kMaxUuidLength = 128;

void setError(QString* error_out, const QString& message) {
    if (error_out != nullptr) {
        *error_out = message;
    }
}

[[nodiscard]] double sanitizeFinite(double value) noexcept {
    return std::isfinite(value) ? value : 0.0;
}

[[nodiscard]] bool isValidCoordinate(double lat_deg, double lon_deg) noexcept {
    return std::isfinite(lat_deg) && std::isfinite(lon_deg) &&
           lat_deg >= -90.0 && lat_deg <= 90.0 &&
           lon_deg >= -180.0 && lon_deg <= 180.0;
}

[[nodiscard]] bool isSafeEventUuid(QStringView uuid) noexcept {
    if (uuid.isEmpty() || uuid.size() > kMaxUuidLength) {
        return false;
    }
    for (const QChar ch : uuid) {
        const ushort code = ch.unicode();
        const bool is_alpha = (code >= 'A' && code <= 'Z') || (code >= 'a' && code <= 'z');
        const bool is_digit = (code >= '0' && code <= '9');
        const bool is_punct = (code == '_' || code == '-');
        if (!is_alpha && !is_digit && !is_punct) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] QString nonNull(const QString& s) {
    return s.isNull() ? QStringLiteral("") : s;
}

[[nodiscard]] QString normalizeSha256(const std::string& raw_sha, const QByteArray& jpeg_bytes) {
    if (!raw_sha.empty()) {
        return QString::fromStdString(raw_sha).trimmed().toLower();
    }
    if (!jpeg_bytes.isEmpty()) {
        return QString::fromLatin1(
            QCryptographicHash::hash(jpeg_bytes, QCryptographicHash::Sha256).toHex());
    }
    return QStringLiteral("");
}

[[nodiscard]] QString qStringFromStdView(std::string_view sv) {
    return QString::fromUtf8(sv.data(), static_cast<int>(sv.size()));
}

[[nodiscard]] QString serializeCameraMountJson(const sar::geo::CameraMount& m) {
    QJsonObject obj;
    obj.insert(QStringLiteral("pitch_deg"), sanitizeFinite(m.pitch_deg));
    obj.insert(QStringLiteral("roll_deg"), sanitizeFinite(m.roll_deg));
    obj.insert(QStringLiteral("yaw_deg"), sanitizeFinite(m.yaw_deg));
    obj.insert(QStringLiteral("frame"), qStringFromStdView(sar::msg::mountFrameToString(m.frame)));
    return QString::fromUtf8(QJsonDocument(obj).toJson(QJsonDocument::Compact));
}

[[nodiscard]] sar::geo::CameraMount deserializeCameraMountJson(const QString& json_str) {
    sar::geo::CameraMount m{};
    const QJsonDocument doc = QJsonDocument::fromJson(json_str.toUtf8());
    if (!doc.isObject()) {
        return m;
    }
    const QJsonObject obj = doc.object();
    if (obj.contains(QStringLiteral("pitch_deg"))) {
        m.pitch_deg = obj.value(QStringLiteral("pitch_deg")).toDouble(m.pitch_deg);
    }
    if (obj.contains(QStringLiteral("roll_deg"))) {
        m.roll_deg = obj.value(QStringLiteral("roll_deg")).toDouble(m.roll_deg);
    }
    if (obj.contains(QStringLiteral("yaw_deg"))) {
        m.yaw_deg = obj.value(QStringLiteral("yaw_deg")).toDouble(m.yaw_deg);
    }
    if (obj.contains(QStringLiteral("frame"))) {
        const QByteArray frame_utf8 = obj.value(QStringLiteral("frame")).toString().toUtf8();
        if (const auto parsed = sar::msg::mountFrameFromString(
                std::string_view(frame_utf8.constData(),
                                 static_cast<std::size_t>(frame_utf8.size())))) {
            m.frame = *parsed;
        }
    }
    return m;
}

[[nodiscard]] SarTarget rowToSarTarget(const QSqlQuery& q) {
    SarTarget t{};
    t.target_id = static_cast<std::uint32_t>(q.value(0).toUInt());
    t.lat_deg = q.value(1).toDouble();
    t.lon_deg = q.value(2).toDouble();
    t.best_confidence = q.value(3).toDouble();
    t.observation_count = q.value(4).toInt();
    t.operator_status =
        operatorStatusFromString(q.value(5).toString()).value_or(OperatorStatus::Pending);
    t.operator_note = q.value(6).toString();
    t.best_event_uuid = q.value(7).toString();
    t.vlm_status = vlmStatusFromString(q.value(8).toString()).value_or(VlmStatus::NotRun);

    const QString vlm_json = q.value(9).toString();
    if (!vlm_json.isEmpty()) {
        const auto parsed = sar::msg::deserializeVlmAssessment(vlm_json.toStdString());
        if (parsed.ok()) {
            t.vlm_assessment = *parsed.value;
            t.has_vlm_assessment = true;
        }
    }

    t.created_ms = q.value(10).toLongLong();
    t.updated_ms = q.value(11).toLongLong();
    return t;
}

[[nodiscard]] SarDetectionRecord rowToDetectionRecord(const QSqlQuery& q) {
    SarDetectionRecord d{};
    d.event_uuid = q.value(0).toString();
    d.target_id = static_cast<std::uint32_t>(q.value(1).toUInt());
    d.session_id = q.value(2).toLongLong();
    d.track_id = static_cast<std::uint32_t>(q.value(3).toUInt());
    d.ts_capture_ms = q.value(4).toLongLong();
    d.ts_send_ms = q.value(5).toLongLong();
    d.gcs_rx_ms = q.value(6).toLongLong();
    d.latency_ms = q.value(7).toLongLong();
    d.vehicle_lat = q.value(8).toDouble();
    d.vehicle_lon = q.value(9).toDouble();
    d.rel_alt_m = q.value(10).toDouble();
    d.yaw_deg = q.value(11).toDouble();
    d.roll_deg = q.value(12).toDouble();
    d.pitch_deg = q.value(13).toDouble();
    d.target_lat = q.value(14).toDouble();
    d.target_lon = q.value(15).toDouble();
    d.geo_source = q.value(16).toString();
    d.camera_mount = deserializeCameraMountJson(q.value(17).toString());
    d.confidence = q.value(18).toDouble();
    d.bbox_norm = sar::geo::NormalizedBbox{
        q.value(19).toDouble(),
        q.value(20).toDouble(),
        q.value(21).toDouble(),
        q.value(22).toDouble(),
    };
    const QByteArray mode_utf8 = q.value(23).toString().toUtf8();
    d.geo_mode = sar::msg::projectionModeFromString(
                     std::string_view(mode_utf8.constData(),
                                      static_cast<std::size_t>(mode_utf8.size())))
                     .value_or(sar::geo::ProjectionMode::AttitudeCompensated);
    d.model_name = q.value(24).toString();
    d.payload_sha256 = q.value(25).toString();
    d.image_path = q.value(26).toString();
    d.is_duplicate_cluster = (q.value(27).toInt() != 0);
    return d;
}

[[nodiscard]] sar::msg::PiHealth rowToPiHealth(const QSqlQuery& q) {
    sar::msg::PiHealth h{};
    h.ts_ms = q.value(1).toLongLong();
    // q.value(2) is gcs_rx_ms
    h.fps = q.value(3).toDouble();
    h.cpu_temp_c = q.value(4).toDouble();
    h.cpu_load_pct = q.value(5).toDouble();
    h.mem_pct = q.value(6).toDouble();
    h.unsynced_count = static_cast<std::uint32_t>(q.value(7).toUInt());
    h.wifi_rssi_dbm = static_cast<std::int32_t>(q.value(8).toInt());
    h.camera_ok = (q.value(9).toInt() != 0);
    h.mavlink_ok = (q.value(10).toInt() != 0);
    h.active_model = q.value(11).toString().toStdString();
    h.dedup_radius_m = q.value(12).toDouble();
    h.camera_mount = deserializeCameraMountJson(q.value(13).toString());
    return h;
}

struct TargetGtMatch {
    SarTarget target;
    GroundTruthPoint gt;
    double error_m{0.0};
};

[[nodiscard]] QList<TargetGtMatch> computeTargetGtMatches(const QList<SarTarget>& target_list,
                                                          const QList<GroundTruthPoint>& gt_list) {
    QList<TargetGtMatch> matches;
    if (gt_list.isEmpty()) {
        return matches;
    }

    for (const SarTarget& t : target_list) {
        if (t.operator_status == OperatorStatus::FalsePositive) {
            continue;
        }
        double best_dist = std::numeric_limits<double>::infinity();
        const GroundTruthPoint* best_gt = nullptr;
        const sar::geo::GeoPoint t_geo{t.lat_deg, t.lon_deg};
        for (const GroundTruthPoint& gt : gt_list) {
            const auto d = sar::geo::haversineDistanceMeters(
                t_geo, sar::geo::GeoPoint{gt.lat_deg, gt.lon_deg});
            if (d.ok() && *d.value < best_dist) {
                best_dist = *d.value;
                best_gt = &gt;
            }
        }
        if (best_gt != nullptr && std::isfinite(best_dist)) {
            matches.append(TargetGtMatch{t, *best_gt, best_dist});
        }
    }
    return matches;
}

[[nodiscard]] bool writeBytesAtomically(const QString& path,
                                        const QByteArray& bytes,
                                        QString* error_out) {
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        setError(error_out, file.errorString());
        return false;
    }
    if (file.write(bytes) != bytes.size()) {
        setError(error_out, file.errorString());
        file.cancelWriting();
        return false;
    }
    if (!file.commit()) {
        setError(error_out, file.errorString());
        return false;
    }
    return true;
}

[[nodiscard]] SarIngestionResult makeRejected(const std::string& event_uuid,
                                              qint64 gcs_rx_ms,
                                              const std::string& error_code,
                                              const std::string& message) {
    return SarIngestionResult{
        .ack =
            sar::msg::DetectionAck{
                .event_uuid = event_uuid,
                .status = sar::msg::DetectionAckStatus::Rejected,
                .gcs_rx_ms = gcs_rx_ms,
                .error_code = error_code,
                .message = message,
            },
        .target_created = false,
        .target_updated = false,
        .target_id = 0,
        .saved_image_path = {},
    };
}

constexpr const char* kTargetSelectCols =
    "SELECT target_id, lat_deg, lon_deg, best_confidence, observation_count, "
    "operator_status, operator_note, best_event_uuid, vlm_status, vlm_json, "
    "created_ms, updated_ms FROM sar_targets ";

constexpr const char* kDetectionSelectCols =
    "SELECT event_uuid, target_id, session_id, track_id, ts_capture_ms, ts_send_ms, "
    "gcs_rx_ms, latency_ms, vehicle_lat, vehicle_lon, rel_alt_m, yaw_deg, roll_deg, "
    "pitch_deg, target_lat, target_lon, geo_source, camera_mount_json, confidence, "
    "bbox_x, bbox_y, bbox_w, bbox_h, geo_mode, model_name, payload_sha256, "
    "image_path, is_duplicate_cluster FROM sar_detections ";

} // namespace

SarDetectionStore::SarDetectionStore(QString db_path, QString captures_dir, QObject* parent)
    : QObject(parent),
      db_path_(std::move(db_path)),
      captures_dir_(std::move(captures_dir)) {
    qRegisterMetaType<OperatorStatus>("OperatorStatus");
    qRegisterMetaType<OperatorStatus>("sar::gcs::OperatorStatus");
    qRegisterMetaType<VlmStatus>("VlmStatus");
    qRegisterMetaType<VlmStatus>("sar::gcs::VlmStatus");
    qRegisterMetaType<SarTarget>("SarTarget");
    qRegisterMetaType<SarTarget>("sar::gcs::SarTarget");
    qRegisterMetaType<SarDetectionRecord>("SarDetectionRecord");
    qRegisterMetaType<SarDetectionRecord>("sar::gcs::SarDetectionRecord");
    qRegisterMetaType<sar::msg::PiHealth>("sar::msg::PiHealth");
}

SarDetectionStore::~SarDetectionStore() {
    close();
}

bool SarDetectionStore::open() {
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

    const quint64 seq = g_sar_store_conn_seq.fetch_add(1, std::memory_order_relaxed) + 1;
    conn_name_ = QStringLiteral("sar_detection_store_%1").arg(seq);

    db_ = QSqlDatabase::addDatabase(QStringLiteral("QSQLITE"), conn_name_);
    db_.setDatabaseName(db_path_);
    if (!db_.open()) {
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn_name_);
        conn_name_.clear();
        return false;
    }

    if (!createSchema() || !reseedFromDb()) {
        db_.close();
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn_name_);
        conn_name_.clear();
        clustered_targets_.clear();
        next_target_id_ = 1;
        return false;
    }

    is_open_ = true;
    return true;
}

void SarDetectionStore::close() {
    clustered_targets_.clear();
    next_target_id_ = 1;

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

bool SarDetectionStore::isOpen() const noexcept {
    return is_open_;
}

bool SarDetectionStore::createSchema() {
    QSqlQuery query(db_);
    const bool pragma_wal = query.exec(QStringLiteral("PRAGMA journal_mode=WAL;"));
    const bool pragma_sync = query.exec(QStringLiteral("PRAGMA synchronous=NORMAL;"));
    const bool pragma_fk = query.exec(QStringLiteral("PRAGMA foreign_keys=ON;"));

    const bool tbl_ver = query.exec(QStringLiteral(
        "CREATE TABLE IF NOT EXISTS schema_version ("
        "version INTEGER PRIMARY KEY);"));
    const bool seed_ver = query.exec(QStringLiteral(
        "INSERT OR IGNORE INTO schema_version(version) VALUES(1);"));

    const bool tbl_targets = query.exec(QStringLiteral(
        "CREATE TABLE IF NOT EXISTS sar_targets ("
        "target_id INTEGER PRIMARY KEY, "
        "lat_deg REAL NOT NULL, "
        "lon_deg REAL NOT NULL, "
        "best_confidence REAL NOT NULL, "
        "observation_count INTEGER NOT NULL, "
        "operator_status TEXT NOT NULL, "
        "operator_note TEXT NOT NULL DEFAULT '', "
        "best_event_uuid TEXT NOT NULL, "
        "vlm_status TEXT NOT NULL DEFAULT 'not_run', "
        "vlm_json TEXT NOT NULL DEFAULT '', "
        "created_ms INTEGER NOT NULL, "
        "updated_ms INTEGER NOT NULL);"));

    const bool tbl_detections = query.exec(QStringLiteral(
        "CREATE TABLE IF NOT EXISTS sar_detections ("
        "event_uuid TEXT PRIMARY KEY, "
        "target_id INTEGER NOT NULL REFERENCES sar_targets(target_id) ON DELETE CASCADE, "
        "session_id INTEGER NOT NULL, "
        "track_id INTEGER NOT NULL, "
        "ts_capture_ms INTEGER NOT NULL, "
        "ts_send_ms INTEGER NOT NULL, "
        "gcs_rx_ms INTEGER NOT NULL, "
        "latency_ms INTEGER NOT NULL, "
        "vehicle_lat REAL NOT NULL, "
        "vehicle_lon REAL NOT NULL, "
        "rel_alt_m REAL NOT NULL, "
        "yaw_deg REAL NOT NULL, "
        "roll_deg REAL NOT NULL, "
        "pitch_deg REAL NOT NULL, "
        "target_lat REAL NOT NULL, "
        "target_lon REAL NOT NULL, "
        "geo_source TEXT NOT NULL, "
        "camera_mount_json TEXT NOT NULL, "
        "confidence REAL NOT NULL, "
        "bbox_x REAL NOT NULL, "
        "bbox_y REAL NOT NULL, "
        "bbox_w REAL NOT NULL, "
        "bbox_h REAL NOT NULL, "
        "geo_mode TEXT NOT NULL, "
        "model_name TEXT NOT NULL, "
        "payload_sha256 TEXT NOT NULL, "
        "image_path TEXT NOT NULL, "
        "is_duplicate_cluster INTEGER NOT NULL);"));

    const bool idx_det_target = query.exec(QStringLiteral(
        "CREATE INDEX IF NOT EXISTS idx_sar_detections_target_id "
        "ON sar_detections(target_id);"));

    const bool tbl_gt = query.exec(QStringLiteral(
        "CREATE TABLE IF NOT EXISTS sar_ground_truth ("
        "gt_id INTEGER PRIMARY KEY AUTOINCREMENT, "
        "label TEXT NOT NULL, "
        "lat_deg REAL NOT NULL, "
        "lon_deg REAL NOT NULL, "
        "notes TEXT NOT NULL DEFAULT '', "
        "created_ms INTEGER NOT NULL);"));

    const bool tbl_health = query.exec(QStringLiteral(
        "CREATE TABLE IF NOT EXISTS sar_pi_health ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT, "
        "ts_ms INTEGER NOT NULL, "
        "gcs_rx_ms INTEGER NOT NULL, "
        "fps REAL NOT NULL, "
        "cpu_temp_c REAL NOT NULL, "
        "cpu_load_pct REAL NOT NULL, "
        "mem_pct REAL NOT NULL, "
        "unsynced_count INTEGER NOT NULL, "
        "wifi_rssi_dbm INTEGER NOT NULL, "
        "camera_ok INTEGER NOT NULL, "
        "mavlink_ok INTEGER NOT NULL, "
        "active_model TEXT NOT NULL, "
        "dedup_radius_m REAL NOT NULL, "
        "camera_mount_json TEXT NOT NULL);"));

    return pragma_wal && pragma_sync && pragma_fk &&
           tbl_ver && seed_ver && tbl_targets && tbl_detections &&
           idx_det_target && tbl_gt && tbl_health;
}

bool SarDetectionStore::reseedFromDb() {
    clustered_targets_.clear();
    next_target_id_ = 1;

    QSqlQuery query(db_);
    if (!query.exec(QStringLiteral(
            "SELECT target_id, lat_deg, lon_deg, best_confidence "
            "FROM sar_targets ORDER BY target_id ASC;"))) {
        return false;
    }

    std::uint32_t max_id = 0;
    while (query.next()) {
        const std::uint32_t id = static_cast<std::uint32_t>(query.value(0).toUInt());
        clustered_targets_.push_back(sar::geo::RegisteredTarget{
            .id = id,
            .location = sar::geo::GeoPoint{query.value(1).toDouble(), query.value(2).toDouble()},
            .best_confidence = query.value(3).toDouble(),
        });
        max_id = std::max(max_id, id);
    }
    next_target_id_ = max_id + 1;
    return true;
}

bool SarDetectionStore::setDeduplicationRadiusMeters(double radius_m) {
    if (!std::isfinite(radius_m) || radius_m < 0.0) {
        return false;
    }
    dedup_radius_m_ = radius_m;
    return true;
}

double SarDetectionStore::deduplicationRadiusMeters() const noexcept {
    return dedup_radius_m_;
}

void SarDetectionStore::setClockOffsetMs(std::optional<qint64> offset_ms) noexcept {
    clock_offset_ms_ = offset_ms;
}

std::optional<qint64> SarDetectionStore::clockOffsetMs() const noexcept {
    return clock_offset_ms_;
}

SarIngestionResult SarDetectionStore::ingestDetection(const sar::msg::DetectionEvent& event,
                                                      const QByteArray& jpeg_bytes,
                                                      qint64 gcs_rx_ms,
                                                      qint64 session_id) {
    if (!is_open_) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "STORE_CLOSED",
                            "Detection store is not open");
    }

    const QString uuid = QString::fromStdString(event.event_uuid);
    if (!isSafeEventUuid(uuid)) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "INVALID_EVENT_UUID",
                            "event_uuid is empty or contains unsafe path characters");
    }

    if (!isValidCoordinate(event.vehicle_lat, event.vehicle_lon)) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "INVALID_COORDINATE",
                            "Invalid vehicle_lat or vehicle_lon");
    }

    if (!std::isfinite(event.confidence) || event.confidence < 0.0 || event.confidence > 1.0) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "INVALID_FIELD_VALUE",
                            "confidence must be finite and within [0, 1]");
    }

    if (event.target_lat.has_value() != event.target_lon.has_value()) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "INVALID_COORDINATE",
                            "target_lat and target_lon must both be set or both omitted");
    }
    if (event.target_lat.has_value() &&
        !isValidCoordinate(*event.target_lat, *event.target_lon)) {
        return makeRejected(event.event_uuid, gcs_rx_ms, "INVALID_COORDINATE",
                            "Invalid target_lat or target_lon");
    }

    const QString effective_sha = normalizeSha256(event.payload_sha256, jpeg_bytes);

    QString target_image_path = QStringLiteral("");
    bool wrote_jpeg = false;
    bool target_created = false;
    bool target_updated = false;
    std::uint32_t assigned_target_id = 0;
    std::size_t matched_cluster_idx = clustered_targets_.size();
    double target_lat = event.vehicle_lat;
    double target_lon = event.vehicle_lon;
    bool is_duplicate_cluster = false;
    QString geo_source = QStringLiteral("vehicle_fallback");
    qint64 latency_ms = 0;

    {
        QSqlQuery tx(db_);
        if (!tx.exec(QStringLiteral("BEGIN IMMEDIATE;"))) {
            return makeRejected(event.event_uuid, gcs_rx_ms, "DB_ERROR",
                                tx.lastError().text().toStdString());
        }

        auto rollbackAndReject = [&](const std::string& code,
                                     const std::string& msg) -> SarIngestionResult {
            tx.exec(QStringLiteral("ROLLBACK;"));
            if (wrote_jpeg && !target_image_path.isEmpty()) {
                QFile::remove(target_image_path);
            }
            return makeRejected(event.event_uuid, gcs_rx_ms, code, msg);
        };

        // 1. Atomic idempotency check inside write transaction
        {
            QSqlQuery existing_q(db_);
            existing_q.prepare(QStringLiteral(
                "SELECT target_id, payload_sha256, vehicle_lat, vehicle_lon, ts_capture_ms "
                "FROM sar_detections WHERE event_uuid = ? LIMIT 1;"));
            existing_q.addBindValue(uuid);
            if (!existing_q.exec()) {
                return rollbackAndReject("DB_ERROR", existing_q.lastError().text().toStdString());
            }

            if (existing_q.next()) {
                const std::uint32_t existing_tid =
                    static_cast<std::uint32_t>(existing_q.value(0).toUInt());
                const QString stored_sha = existing_q.value(1).toString().trimmed().toLower();
                const double stored_vlat = existing_q.value(2).toDouble();
                const double stored_vlon = existing_q.value(3).toDouble();
                const qint64 stored_ts = existing_q.value(4).toLongLong();

                bool is_same_event = false;
                if (!stored_sha.isEmpty() || !effective_sha.isEmpty()) {
                    is_same_event = (!stored_sha.isEmpty() && !effective_sha.isEmpty() &&
                                     stored_sha == effective_sha);
                } else {
                    is_same_event = (stored_ts == event.ts_capture_ms) &&
                                    (std::abs(stored_vlat - event.vehicle_lat) <= 1e-7) &&
                                    (std::abs(stored_vlon - event.vehicle_lon) <= 1e-7);
                }

                tx.exec(QStringLiteral("ROLLBACK;"));
                if (is_same_event) {
                    return SarIngestionResult{
                        .ack =
                            sar::msg::DetectionAck{
                                .event_uuid = event.event_uuid,
                                .status = sar::msg::DetectionAckStatus::DuplicateAck,
                                .gcs_rx_ms = gcs_rx_ms,
                                .error_code = {},
                                .message = "Duplicate event acknowledged",
                            },
                        .target_created = false,
                        .target_updated = false,
                        .target_id = existing_tid,
                        .saved_image_path = {},
                    };
                }
                return makeRejected(event.event_uuid, gcs_rx_ms, "IDEMPOTENCY_CONFLICT",
                                    "Conflicting payload for existing event_uuid");
            }
        }

        // 2. Geo-coordinate resolution chain: pi5 -> gcs_projected -> vehicle_fallback
        if (event.target_lat.has_value() && event.target_lon.has_value()) {
            target_lat = *event.target_lat;
            target_lon = *event.target_lon;
            geo_source = QStringLiteral("pi5");
        } else {
            const sar::geo::VehiclePose pose{
                event.vehicle_lat,
                event.vehicle_lon,
                event.rel_alt_m,
                event.yaw_deg,
                event.roll_deg,
                event.pitch_deg,
            };
            const sar::geo::CameraIntrinsics intrinsics{};
            const sar::geo::PixelPoint ground_px =
                sar::geo::bboxGroundPixel(event.bbox_norm, intrinsics);
            const auto proj = sar::geo::projectPixelToGround(
                pose, intrinsics, event.camera_mount, ground_px, event.geo_mode);
            if (proj.ok()) {
                target_lat = proj.value->lat_deg;
                target_lon = proj.value->lon_deg;
                geo_source = QStringLiteral("gcs_projected");
            } else {
                target_lat = event.vehicle_lat;
                target_lon = event.vehicle_lon;
                geo_source = QStringLiteral("vehicle_fallback");
            }
        }

        // 3. Latency computation with optional clock offset
        const qint64 estimated_capture_gcs =
            clock_offset_ms_.has_value() ? (event.ts_capture_ms + *clock_offset_ms_)
                                         : event.ts_capture_ms;
        latency_ms = std::max<qint64>(0, gcs_rx_ms - estimated_capture_gcs);

        // 4. Spatial clustering against DB-seeded targets using Haversine
        const sar::geo::GeoPoint candidate_geo{target_lat, target_lon};
        double min_dist = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < clustered_targets_.size(); ++i) {
            const auto d =
                sar::geo::haversineDistanceMeters(clustered_targets_[i].location, candidate_geo);
            if (d.ok() && *d.value <= dedup_radius_m_ && *d.value < min_dist) {
                min_dist = *d.value;
                matched_cluster_idx = i;
            }
        }

        if (matched_cluster_idx < clustered_targets_.size()) {
            is_duplicate_cluster = true;
            assigned_target_id = clustered_targets_[matched_cluster_idx].id;
            target_updated = true;

            QSqlQuery upd(db_);
            if (event.confidence > clustered_targets_[matched_cluster_idx].best_confidence) {
                upd.prepare(QStringLiteral(
                    "UPDATE sar_targets SET "
                    "lat_deg = ?, lon_deg = ?, best_confidence = ?, best_event_uuid = ?, "
                    "observation_count = observation_count + 1, updated_ms = ? "
                    "WHERE target_id = ?;"));
                upd.addBindValue(target_lat);
                upd.addBindValue(target_lon);
                upd.addBindValue(event.confidence);
                upd.addBindValue(uuid);
                upd.addBindValue(gcs_rx_ms);
                upd.addBindValue(static_cast<qint64>(assigned_target_id));
            } else {
                upd.prepare(QStringLiteral(
                    "UPDATE sar_targets SET "
                    "observation_count = observation_count + 1, updated_ms = ? "
                    "WHERE target_id = ?;"));
                upd.addBindValue(gcs_rx_ms);
                upd.addBindValue(static_cast<qint64>(assigned_target_id));
            }
            if (!upd.exec()) {
                return rollbackAndReject("DB_ERROR", upd.lastError().text().toStdString());
            }
        } else {
            is_duplicate_cluster = false;
            assigned_target_id = next_target_id_;
            target_created = true;

            QSqlQuery ins_t(db_);
            ins_t.prepare(QStringLiteral(
                "INSERT INTO sar_targets ("
                "target_id, lat_deg, lon_deg, best_confidence, observation_count, "
                "operator_status, operator_note, best_event_uuid, vlm_status, vlm_json, "
                "created_ms, updated_ms) "
                "VALUES (?, ?, ?, ?, 1, 'pending', '', ?, 'not_run', '', ?, ?);"));
            ins_t.addBindValue(static_cast<qint64>(assigned_target_id));
            ins_t.addBindValue(target_lat);
            ins_t.addBindValue(target_lon);
            ins_t.addBindValue(event.confidence);
            ins_t.addBindValue(uuid);
            ins_t.addBindValue(gcs_rx_ms);
            ins_t.addBindValue(gcs_rx_ms);
            if (!ins_t.exec()) {
                return rollbackAndReject("DB_ERROR", ins_t.lastError().text().toStdString());
            }
        }

        // 5. Prepare JPEG destination path (saved via QSaveFile only after SQL statements succeed)
        if (!jpeg_bytes.isEmpty()) {
            if (captures_dir_.isEmpty()) {
                return rollbackAndReject("IO_ERROR", "captures_dir is empty");
            }
            const QDir cap_dir(captures_dir_);
            if (!cap_dir.exists() && !cap_dir.mkpath(QStringLiteral("."))) {
                return rollbackAndReject("IO_ERROR", "Failed to create captures directory");
            }
            target_image_path = cap_dir.filePath(uuid + QStringLiteral(".jpg"));
        }

        // 6. Insert detection row inside transaction
        const QString mount_json = serializeCameraMountJson(event.camera_mount);
        const QString geo_mode_str = qStringFromStdView(sar::msg::projectionModeToString(event.geo_mode));
        {
            QSqlQuery ins_d(db_);
            ins_d.prepare(QStringLiteral(
                "INSERT INTO sar_detections ("
                "event_uuid, target_id, session_id, track_id, ts_capture_ms, ts_send_ms, "
                "gcs_rx_ms, latency_ms, vehicle_lat, vehicle_lon, rel_alt_m, yaw_deg, "
                "roll_deg, pitch_deg, target_lat, target_lon, geo_source, camera_mount_json, "
                "confidence, bbox_x, bbox_y, bbox_w, bbox_h, geo_mode, model_name, "
                "payload_sha256, image_path, is_duplicate_cluster) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);"));
            ins_d.addBindValue(uuid);
            ins_d.addBindValue(static_cast<qint64>(assigned_target_id));
            ins_d.addBindValue(session_id);
            ins_d.addBindValue(static_cast<qint64>(event.track_id));
            ins_d.addBindValue(event.ts_capture_ms);
            ins_d.addBindValue(event.ts_send_ms);
            ins_d.addBindValue(gcs_rx_ms);
            ins_d.addBindValue(latency_ms);
            ins_d.addBindValue(event.vehicle_lat);
            ins_d.addBindValue(event.vehicle_lon);
            ins_d.addBindValue(sanitizeFinite(event.rel_alt_m));
            ins_d.addBindValue(sanitizeFinite(event.yaw_deg));
            ins_d.addBindValue(sanitizeFinite(event.roll_deg));
            ins_d.addBindValue(sanitizeFinite(event.pitch_deg));
            ins_d.addBindValue(target_lat);
            ins_d.addBindValue(target_lon);
            ins_d.addBindValue(geo_source);
            ins_d.addBindValue(mount_json);
            ins_d.addBindValue(event.confidence);
            ins_d.addBindValue(sanitizeFinite(event.bbox_norm.x));
            ins_d.addBindValue(sanitizeFinite(event.bbox_norm.y));
            ins_d.addBindValue(sanitizeFinite(event.bbox_norm.w));
            ins_d.addBindValue(sanitizeFinite(event.bbox_norm.h));
            ins_d.addBindValue(nonNull(geo_mode_str));
            ins_d.addBindValue(nonNull(QString::fromStdString(event.model_name)));
            ins_d.addBindValue(nonNull(effective_sha));
            ins_d.addBindValue(nonNull(target_image_path));
            ins_d.addBindValue(is_duplicate_cluster ? 1 : 0);
            if (!ins_d.exec()) {
                return rollbackAndReject("DB_ERROR", ins_d.lastError().text().toStdString());
            }
        }

        // 7. Save JPEG atomically via QSaveFile before DB COMMIT
        if (!jpeg_bytes.isEmpty()) {
            QString io_err;
            if (!writeBytesAtomically(target_image_path, jpeg_bytes, &io_err)) {
                return rollbackAndReject("IO_ERROR", io_err.toStdString());
            }
            wrote_jpeg = true;
        }

        // 8. Commit SQLite transaction; clean up JPEG on failure
        if (!tx.exec(QStringLiteral("COMMIT;"))) {
            return rollbackAndReject("DB_ERROR", tx.lastError().text().toStdString());
        }
    }

    // 9. Update in-memory cluster cache only after DB COMMIT succeeded
    if (target_created) {
        clustered_targets_.push_back(sar::geo::RegisteredTarget{
            .id = assigned_target_id,
            .location = sar::geo::GeoPoint{target_lat, target_lon},
            .best_confidence = event.confidence,
        });
        next_target_id_ = assigned_target_id + 1;
    } else if (matched_cluster_idx < clustered_targets_.size() &&
               event.confidence > clustered_targets_[matched_cluster_idx].best_confidence) {
        clustered_targets_[matched_cluster_idx].location = sar::geo::GeoPoint{target_lat, target_lon};
        clustered_targets_[matched_cluster_idx].best_confidence = event.confidence;
    }

    // 10. Emit Qt signals only after commit
    if (const auto target_opt = targetById(assigned_target_id)) {
        if (target_created) {
            emit targetAdded(*target_opt);
        } else if (target_updated) {
            emit targetUpdated(*target_opt);
        }
    }
    if (const auto det_opt = detectionByUuid(uuid)) {
        emit detectionAdded(*det_opt);
    }

    return SarIngestionResult{
        .ack =
            sar::msg::DetectionAck{
                .event_uuid = event.event_uuid,
                .status = sar::msg::DetectionAckStatus::Accepted,
                .gcs_rx_ms = gcs_rx_ms,
                .error_code = {},
                .message = "Accepted",
            },
        .target_created = target_created,
        .target_updated = target_updated,
        .target_id = assigned_target_id,
        .saved_image_path = target_image_path,
    };
}

bool SarDetectionStore::updateOperatorStatus(std::uint32_t target_id,
                                             OperatorStatus status,
                                             const QString& note) {
    if (!is_open_ || !targetById(target_id).has_value()) {
        return false;
    }

    const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
    {
        QSqlQuery q(db_);
        q.prepare(QStringLiteral(
            "UPDATE sar_targets SET operator_status = ?, operator_note = ?, updated_ms = ? "
            "WHERE target_id = ?;"));
        q.addBindValue(operatorStatusToString(status));
        q.addBindValue(nonNull(note));
        q.addBindValue(now_ms);
        q.addBindValue(static_cast<qint64>(target_id));
        if (!q.exec()) {
            return false;
        }
    }

    if (const auto updated = targetById(target_id)) {
        emit targetUpdated(*updated);
    }
    return true;
}

bool SarDetectionStore::updateTargetVlmResult(
    std::uint32_t target_id,
    VlmStatus status,
    const std::optional<sar::msg::VlmAssessment>& assessment) {
    if (!is_open_ || !targetById(target_id).has_value()) {
        return false;
    }

    QString vlm_json = QStringLiteral("");
    if (assessment.has_value()) {
        const auto serialized = sar::msg::serializeVlmAssessment(*assessment);
        if (!serialized.ok()) {
            return false;
        }
        vlm_json = nonNull(QString::fromStdString(*serialized.value));
    }

    const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
    {
        QSqlQuery q(db_);
        q.prepare(QStringLiteral(
            "UPDATE sar_targets SET vlm_status = ?, vlm_json = ?, updated_ms = ? "
            "WHERE target_id = ?;"));
        q.addBindValue(vlmStatusToString(status));
        q.addBindValue(vlm_json);
        q.addBindValue(now_ms);
        q.addBindValue(static_cast<qint64>(target_id));
        if (!q.exec()) {
            return false;
        }
    }

    if (const auto updated = targetById(target_id)) {
        emit targetUpdated(*updated);
    }
    return true;
}

void SarDetectionStore::logPiHealth(const sar::msg::PiHealth& health, qint64 gcs_rx_ms) {
    if (!is_open_) {
        return;
    }

    QSqlQuery q(db_);
    q.prepare(QStringLiteral(
        "INSERT INTO sar_pi_health ("
        "ts_ms, gcs_rx_ms, fps, cpu_temp_c, cpu_load_pct, mem_pct, "
        "unsynced_count, wifi_rssi_dbm, camera_ok, mavlink_ok, "
        "active_model, dedup_radius_m, camera_mount_json) "
        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);"));
    q.addBindValue(health.ts_ms);
    q.addBindValue(gcs_rx_ms);
    q.addBindValue(sanitizeFinite(health.fps));
    q.addBindValue(sanitizeFinite(health.cpu_temp_c));
    q.addBindValue(sanitizeFinite(health.cpu_load_pct));
    q.addBindValue(sanitizeFinite(health.mem_pct));
    q.addBindValue(static_cast<qint64>(health.unsynced_count));
    q.addBindValue(static_cast<int>(health.wifi_rssi_dbm));
    q.addBindValue(health.camera_ok ? 1 : 0);
    q.addBindValue(health.mavlink_ok ? 1 : 0);
    q.addBindValue(nonNull(QString::fromStdString(health.active_model)));
    q.addBindValue(sanitizeFinite(health.dedup_radius_m));
    q.addBindValue(nonNull(serializeCameraMountJson(health.camera_mount)));
    if (q.exec()) {
        emit piHealthLogged(health);
    }
}

QList<SarTarget> SarDetectionStore::targets() const {
    QList<SarTarget> list;
    if (!is_open_) {
        return list;
    }
    QSqlQuery q(db_);
    if (q.exec(QString::fromLatin1(kTargetSelectCols) +
               QStringLiteral("ORDER BY target_id ASC;"))) {
        while (q.next()) {
            list.append(rowToSarTarget(q));
        }
    }
    return list;
}

std::optional<SarTarget> SarDetectionStore::targetById(std::uint32_t target_id) const {
    if (!is_open_ || target_id == 0) {
        return std::nullopt;
    }
    QSqlQuery q(db_);
    q.prepare(QString::fromLatin1(kTargetSelectCols) +
              QStringLiteral("WHERE target_id = ? LIMIT 1;"));
    q.addBindValue(static_cast<qint64>(target_id));
    if (q.exec() && q.next()) {
        return rowToSarTarget(q);
    }
    return std::nullopt;
}

QList<SarDetectionRecord> SarDetectionStore::detectionsForTarget(std::uint32_t target_id) const {
    QList<SarDetectionRecord> list;
    if (!is_open_ || target_id == 0) {
        return list;
    }
    QSqlQuery q(db_);
    q.prepare(QString::fromLatin1(kDetectionSelectCols) +
              QStringLiteral("WHERE target_id = ? ORDER BY gcs_rx_ms ASC, event_uuid ASC;"));
    q.addBindValue(static_cast<qint64>(target_id));
    if (q.exec()) {
        while (q.next()) {
            list.append(rowToDetectionRecord(q));
        }
    }
    return list;
}

std::optional<SarDetectionRecord> SarDetectionStore::detectionByUuid(const QString& event_uuid) const {
    if (!is_open_ || event_uuid.isEmpty()) {
        return std::nullopt;
    }
    QSqlQuery q(db_);
    q.prepare(QString::fromLatin1(kDetectionSelectCols) +
              QStringLiteral("WHERE event_uuid = ? LIMIT 1;"));
    q.addBindValue(event_uuid);
    if (q.exec() && q.next()) {
        return rowToDetectionRecord(q);
    }
    return std::nullopt;
}

QList<SarDetectionRecord> SarDetectionStore::allDetections() const {
    QList<SarDetectionRecord> list;
    if (!is_open_) {
        return list;
    }
    QSqlQuery q(db_);
    if (q.exec(QString::fromLatin1(kDetectionSelectCols) +
               QStringLiteral("ORDER BY gcs_rx_ms ASC, event_uuid ASC;"))) {
        while (q.next()) {
            list.append(rowToDetectionRecord(q));
        }
    }
    return list;
}

std::optional<sar::msg::PiHealth> SarDetectionStore::latestPiHealth() const {
    if (!is_open_) {
        return std::nullopt;
    }
    QSqlQuery q(db_);
    if (q.exec(QStringLiteral(
            "SELECT id, ts_ms, gcs_rx_ms, fps, cpu_temp_c, cpu_load_pct, mem_pct, "
            "unsynced_count, wifi_rssi_dbm, camera_ok, mavlink_ok, active_model, "
            "dedup_radius_m, camera_mount_json "
            "FROM sar_pi_health ORDER BY id DESC LIMIT 1;")) &&
        q.next()) {
        return rowToPiHealth(q);
    }
    return std::nullopt;
}

QList<sar::msg::PiHealth> SarDetectionStore::piHealthHistory() const {
    QList<sar::msg::PiHealth> list;
    if (!is_open_) {
        return list;
    }
    QSqlQuery q(db_);
    if (q.exec(QStringLiteral(
            "SELECT id, ts_ms, gcs_rx_ms, fps, cpu_temp_c, cpu_load_pct, mem_pct, "
            "unsynced_count, wifi_rssi_dbm, camera_ok, mavlink_ok, active_model, "
            "dedup_radius_m, camera_mount_json "
            "FROM sar_pi_health ORDER BY id ASC;"))) {
        while (q.next()) {
            list.append(rowToPiHealth(q));
        }
    }
    return list;
}

qint64 SarDetectionStore::addGroundTruth(const QString& label,
                                         double lat_deg,
                                         double lon_deg,
                                         const QString& notes) {
    if (!is_open_ || label.trimmed().isEmpty() || !isValidCoordinate(lat_deg, lon_deg)) {
        return -1;
    }

    const qint64 now_ms = QDateTime::currentMSecsSinceEpoch();
    qint64 inserted_id = -1;
    {
        QSqlQuery q(db_);
        q.prepare(QStringLiteral(
            "INSERT INTO sar_ground_truth (label, lat_deg, lon_deg, notes, created_ms) "
            "VALUES (?, ?, ?, ?, ?);"));
        q.addBindValue(nonNull(label));
        q.addBindValue(lat_deg);
        q.addBindValue(lon_deg);
        q.addBindValue(nonNull(notes));
        q.addBindValue(now_ms);
        if (q.exec()) {
            inserted_id = q.lastInsertId().toLongLong();
        }
    }
    if (inserted_id > 0) {
        emit groundTruthChanged();
    }
    return inserted_id;
}

bool SarDetectionStore::removeGroundTruth(qint64 gt_id) {
    if (!is_open_ || gt_id <= 0) {
        return false;
    }

    bool removed = false;
    {
        QSqlQuery q(db_);
        q.prepare(QStringLiteral("DELETE FROM sar_ground_truth WHERE gt_id = ?;"));
        q.addBindValue(gt_id);
        if (q.exec() && q.numRowsAffected() > 0) {
            removed = true;
        }
    }
    if (removed) {
        emit groundTruthChanged();
    }
    return removed;
}

QList<GroundTruthPoint> SarDetectionStore::groundTruthPoints() const {
    QList<GroundTruthPoint> list;
    if (!is_open_) {
        return list;
    }

    QSqlQuery q(db_);
    if (q.exec(QStringLiteral(
            "SELECT gt_id, label, lat_deg, lon_deg, notes, created_ms "
            "FROM sar_ground_truth ORDER BY gt_id ASC;"))) {
        while (q.next()) {
            list.append(GroundTruthPoint{
                .gt_id = q.value(0).toLongLong(),
                .label = q.value(1).toString(),
                .lat_deg = q.value(2).toDouble(),
                .lon_deg = q.value(3).toDouble(),
                .notes = q.value(4).toString(),
                .created_ms = q.value(5).toLongLong(),
            });
        }
    }
    return list;
}

SarExperimentMetrics SarDetectionStore::computeMetrics() const {
    SarExperimentMetrics m{};
    if (!is_open_) {
        return m;
    }

    const QList<SarTarget> target_list = targets();
    m.total_targets = static_cast<int>(target_list.size());
    for (const SarTarget& t : target_list) {
        switch (t.operator_status) {
            case OperatorStatus::Pending:
                ++m.pending_targets;
                break;
            case OperatorStatus::Confirmed:
                ++m.confirmed_targets;
                break;
            case OperatorStatus::FalsePositive:
                ++m.false_positive_targets;
                break;
        }
    }

    {
        QSqlQuery q(db_);
        if (q.exec(QStringLiteral(
                "SELECT COUNT(*), "
                "COALESCE(SUM(CASE WHEN is_duplicate_cluster != 0 THEN 1 ELSE 0 END), 0), "
                "COALESCE(AVG(latency_ms), 0.0), "
                "COALESCE(MAX(latency_ms), 0.0) "
                "FROM sar_detections;")) &&
            q.next()) {
            m.total_detections = q.value(0).toInt();
            m.duplicate_clusters = q.value(1).toInt();
            if (m.total_detections > 0) {
                m.mean_latency_ms = q.value(2).toDouble();
                m.max_latency_ms = q.value(3).toDouble();
                m.duplicate_pin_ratio_pct =
                    100.0 * static_cast<double>(m.duplicate_clusters) /
                    static_cast<double>(m.total_detections);
            }
        }
    }

    {
        QSqlQuery q(db_);
        if (q.exec(QStringLiteral("SELECT COALESCE(AVG(fps), 0.0) FROM sar_pi_health;")) &&
            q.next()) {
            m.mean_pi_fps = q.value(0).toDouble();
        }
    }

    const QList<TargetGtMatch> matches = computeTargetGtMatches(target_list, groundTruthPoints());
    m.gt_matched_count = static_cast<int>(matches.size());
    if (m.gt_matched_count > 0) {
        double sum = 0.0;
        double max_err = 0.0;
        for (const TargetGtMatch& match : matches) {
            sum += match.error_m;
            max_err = std::max(max_err, match.error_m);
        }
        const double mean = sum / static_cast<double>(m.gt_matched_count);
        m.mean_pos_error_m = mean;
        m.max_pos_error_m = max_err;

        if (m.gt_matched_count >= 2) {
            double sq_sum = 0.0;
            for (const TargetGtMatch& match : matches) {
                const double diff = match.error_m - mean;
                sq_sum += diff * diff;
            }
            m.stddev_pos_error_m =
                std::sqrt(sq_sum / static_cast<double>(m.gt_matched_count - 1));
        } else {
            m.stddev_pos_error_m = 0.0;
        }
    }

    return m;
}

bool SarDetectionStore::exportExperimentCsvBundle(const QString& output_dir,
                                                  QString* error_out) const {
    if (!is_open_) {
        setError(error_out, QStringLiteral("SAR detection store is not open."));
        return false;
    }
    if (output_dir.trimmed().isEmpty()) {
        setError(error_out, QStringLiteral("Output directory must not be empty."));
        return false;
    }

    const QDir dir(output_dir);
    if (!dir.exists() && !dir.mkpath(QStringLiteral("."))) {
        setError(error_out, QStringLiteral("Failed to create CSV output directory."));
        return false;
    }

    // 1. sar_detections.csv
    {
        QStringList lines;
        lines.append(QStringLiteral(
            "event_uuid,target_id,session_id,track_id,ts_capture_ms,ts_send_ms,gcs_rx_ms,"
            "latency_ms,vehicle_lat,vehicle_lon,rel_alt_m,yaw_deg,roll_deg,pitch_deg,"
            "target_lat,target_lon,geo_source,camera_mount_json,confidence,"
            "bbox_x,bbox_y,bbox_w,bbox_h,geo_mode,model_name,payload_sha256,"
            "image_path,is_duplicate_cluster"));

        for (const SarDetectionRecord& d : allDetections()) {
            const QStringList cols{
                escapeCsvField(d.event_uuid),
                QString::number(d.target_id),
                QString::number(d.session_id),
                QString::number(d.track_id),
                QString::number(d.ts_capture_ms),
                QString::number(d.ts_send_ms),
                QString::number(d.gcs_rx_ms),
                QString::number(d.latency_ms),
                QString::number(d.vehicle_lat, 'f', 7),
                QString::number(d.vehicle_lon, 'f', 7),
                QString::number(d.rel_alt_m, 'g', 9),
                QString::number(d.yaw_deg, 'g', 9),
                QString::number(d.roll_deg, 'g', 9),
                QString::number(d.pitch_deg, 'g', 9),
                QString::number(d.target_lat, 'f', 7),
                QString::number(d.target_lon, 'f', 7),
                escapeCsvField(d.geo_source),
                escapeCsvField(serializeCameraMountJson(d.camera_mount)),
                QString::number(d.confidence, 'g', 6),
                QString::number(d.bbox_norm.x, 'g', 6),
                QString::number(d.bbox_norm.y, 'g', 6),
                QString::number(d.bbox_norm.w, 'g', 6),
                QString::number(d.bbox_norm.h, 'g', 6),
                escapeCsvField(qStringFromStdView(sar::msg::projectionModeToString(d.geo_mode))),
                escapeCsvField(d.model_name),
                escapeCsvField(d.payload_sha256),
                escapeCsvField(d.image_path),
                QString::number(d.is_duplicate_cluster ? 1 : 0),
            };
            lines.append(cols.join(QLatin1Char(',')));
        }

        const QByteArray payload = (lines.join(QLatin1Char('\n')) + QLatin1Char('\n')).toUtf8();
        if (!writeBytesAtomically(dir.filePath(QStringLiteral("sar_detections.csv")), payload,
                                  error_out)) {
            return false;
        }
    }

    // 2. sar_gt_errors.csv
    {
        QStringList lines;
        lines.append(QStringLiteral(
            "target_id,operator_status,operator_note,best_confidence,observation_count,"
            "target_lat,target_lon,nearest_gt_id,nearest_gt_label,nearest_gt_notes,"
            "gt_lat,gt_lon,pos_error_m,vlm_status"));

        const QList<TargetGtMatch> matches =
            computeTargetGtMatches(targets(), groundTruthPoints());
        for (const TargetGtMatch& match : matches) {
            const QStringList cols{
                QString::number(match.target.target_id),
                escapeCsvField(operatorStatusToString(match.target.operator_status)),
                escapeCsvField(match.target.operator_note),
                QString::number(match.target.best_confidence, 'g', 6),
                QString::number(match.target.observation_count),
                QString::number(match.target.lat_deg, 'f', 7),
                QString::number(match.target.lon_deg, 'f', 7),
                QString::number(match.gt.gt_id),
                escapeCsvField(match.gt.label),
                escapeCsvField(match.gt.notes),
                QString::number(match.gt.lat_deg, 'f', 7),
                QString::number(match.gt.lon_deg, 'f', 7),
                QString::number(match.error_m, 'f', 4),
                escapeCsvField(vlmStatusToString(match.target.vlm_status)),
            };
            lines.append(cols.join(QLatin1Char(',')));
        }

        const QByteArray payload = (lines.join(QLatin1Char('\n')) + QLatin1Char('\n')).toUtf8();
        if (!writeBytesAtomically(dir.filePath(QStringLiteral("sar_gt_errors.csv")), payload,
                                  error_out)) {
            return false;
        }
    }

    // 3. sar_pi_health.csv
    {
        QStringList lines;
        lines.append(QStringLiteral(
            "id,ts_ms,gcs_rx_ms,fps,cpu_temp_c,cpu_load_pct,mem_pct,unsynced_count,"
            "wifi_rssi_dbm,camera_ok,mavlink_ok,active_model,dedup_radius_m,camera_mount_json"));

        QSqlQuery q(db_);
        if (!q.exec(QStringLiteral(
                "SELECT id, ts_ms, gcs_rx_ms, fps, cpu_temp_c, cpu_load_pct, mem_pct, "
                "unsynced_count, wifi_rssi_dbm, camera_ok, mavlink_ok, active_model, "
                "dedup_radius_m, camera_mount_json "
                "FROM sar_pi_health ORDER BY id ASC;"))) {
            setError(error_out, q.lastError().text());
            return false;
        }
        while (q.next()) {
            const QStringList cols{
                QString::number(q.value(0).toLongLong()),
                QString::number(q.value(1).toLongLong()),
                QString::number(q.value(2).toLongLong()),
                QString::number(q.value(3).toDouble(), 'g', 6),
                QString::number(q.value(4).toDouble(), 'g', 6),
                QString::number(q.value(5).toDouble(), 'g', 6),
                QString::number(q.value(6).toDouble(), 'g', 6),
                QString::number(q.value(7).toUInt()),
                QString::number(q.value(8).toInt()),
                QString::number(q.value(9).toInt()),
                QString::number(q.value(10).toInt()),
                escapeCsvField(q.value(11).toString()),
                QString::number(q.value(12).toDouble(), 'g', 6),
                escapeCsvField(q.value(13).toString()),
            };
            lines.append(cols.join(QLatin1Char(',')));
        }

        const QByteArray payload = (lines.join(QLatin1Char('\n')) + QLatin1Char('\n')).toUtf8();
        if (!writeBytesAtomically(dir.filePath(QStringLiteral("sar_pi_health.csv")), payload,
                                  error_out)) {
            return false;
        }
    }

    // 4. sar_kpi_summary.csv
    {
        const SarExperimentMetrics m = computeMetrics();
        const QStringList lines{
            QStringLiteral("metric,value"),
            QStringLiteral("dedup_radius_m,%1").arg(QString::number(dedup_radius_m_, 'g', 6)),
            QStringLiteral("total_detections,%1").arg(m.total_detections),
            QStringLiteral("total_targets,%1").arg(m.total_targets),
            QStringLiteral("confirmed_targets,%1").arg(m.confirmed_targets),
            QStringLiteral("false_positive_targets,%1").arg(m.false_positive_targets),
            QStringLiteral("pending_targets,%1").arg(m.pending_targets),
            QStringLiteral("duplicate_clusters,%1").arg(m.duplicate_clusters),
            QStringLiteral("duplicate_pin_ratio_pct,%1")
                .arg(QString::number(m.duplicate_pin_ratio_pct, 'g', 9)),
            QStringLiteral("mean_latency_ms,%1").arg(QString::number(m.mean_latency_ms, 'g', 9)),
            QStringLiteral("max_latency_ms,%1").arg(QString::number(m.max_latency_ms, 'g', 9)),
            QStringLiteral("mean_pi_fps,%1").arg(QString::number(m.mean_pi_fps, 'g', 9)),
            QStringLiteral("gt_matched_count,%1").arg(m.gt_matched_count),
            QStringLiteral("mean_pos_error_m,%1").arg(QString::number(m.mean_pos_error_m, 'g', 9)),
            QStringLiteral("stddev_pos_error_m,%1")
                .arg(QString::number(m.stddev_pos_error_m, 'g', 9)),
            QStringLiteral("max_pos_error_m,%1").arg(QString::number(m.max_pos_error_m, 'g', 9)),
        };

        const QByteArray payload = (lines.join(QLatin1Char('\n')) + QLatin1Char('\n')).toUtf8();
        if (!writeBytesAtomically(dir.filePath(QStringLiteral("sar_kpi_summary.csv")), payload,
                                  error_out)) {
            return false;
        }
    }

    return true;
}

QString SarDetectionStore::escapeCsvField(const QString& value, bool sanitize_formula) {
    QString out = value;
    if (sanitize_formula && !out.isEmpty()) {
        const QChar first = out.at(0);
        if (first == QLatin1Char('=') || first == QLatin1Char('+') ||
            first == QLatin1Char('-') || first == QLatin1Char('@') ||
            first == QLatin1Char('\t') || first == QLatin1Char('\r')) {
            out.prepend(QLatin1Char('\''));
        }
    }

    const bool needs_quotes = out.contains(QLatin1Char(',')) ||
                              out.contains(QLatin1Char('"')) ||
                              out.contains(QLatin1Char('\n')) ||
                              out.contains(QLatin1Char('\r'));
    if (!needs_quotes) {
        return out;
    }

    out.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QLatin1Char('"') + out + QLatin1Char('"');
}

} // namespace sar::gcs
