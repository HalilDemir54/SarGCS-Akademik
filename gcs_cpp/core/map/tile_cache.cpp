#include "core/map/tile_cache.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <numbers>
#include <utility>

#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QSqlQuery>
#include <QUrl>
#include <QVariant>

namespace sar::gcs {

namespace {

constexpr double kMaxMercatorLat = 85.05112878;
constexpr int kMaxConcurrentRequests = 4;
constexpr int kMaxBoundsGridTiles = 16384;
constexpr char kUserAgent[] = "SarGcs/1.0";

std::atomic<quint64> g_tile_cache_conn_seq{0};

[[nodiscard]] int clampZoom(int zoom) noexcept {
    return std::clamp(zoom, TileCache::kMinZoom, TileCache::kMaxZoom);
}

[[nodiscard]] double clampLat(double lat) noexcept {
    if (!std::isfinite(lat)) {
        return 0.0;
    }
    return std::clamp(lat, -kMaxMercatorLat, kMaxMercatorLat);
}

[[nodiscard]] double normalizeLon(double lon) noexcept {
    if (!std::isfinite(lon)) {
        return 0.0;
    }
    if (lon >= -180.0 && lon <= 180.0) {
        return lon;
    }
    double wrapped = std::fmod(lon + 180.0, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    return wrapped - 180.0;
}

} // namespace

TileCache::TileCache(QString db_path, QObject* parent)
    : QObject(parent),
      db_path_(std::move(db_path)) {
    qRegisterMetaType<TileProvider>("sar::gcs::TileProvider");
    qRegisterMetaType<TileCoord>("sar::gcs::TileCoord");
}

TileCache::~TileCache() {
    close();
}

bool TileCache::open() {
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

    const quint64 seq = g_tile_cache_conn_seq.fetch_add(1, std::memory_order_relaxed) + 1;
    conn_name_ = QStringLiteral("sar_tile_cache_%1").arg(seq);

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
        if (db_path_ != QStringLiteral(":memory:")) {
            query.exec(QStringLiteral("PRAGMA journal_mode=WAL;"));
            query.exec(QStringLiteral("PRAGMA synchronous=NORMAL;"));
        }
        schema_ok = query.exec(QStringLiteral(
            "CREATE TABLE IF NOT EXISTS tiles ("
            "provider TEXT NOT NULL, "
            "z INTEGER NOT NULL, "
            "x INTEGER NOT NULL, "
            "y INTEGER NOT NULL, "
            "fetched_at INTEGER NOT NULL, "
            "image BLOB NOT NULL, "
            "PRIMARY KEY(provider, z, x, y));"));
    }

    if (!schema_ok) {
        db_.close();
        db_ = QSqlDatabase();
        QSqlDatabase::removeDatabase(conn_name_);
        conn_name_.clear();
        return false;
    }

    is_open_ = true;
    return true;
}

void TileCache::close() {
    abortAllNetworkReplies();
    ram_cache_.clear();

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

bool TileCache::isOpen() const noexcept {
    return is_open_;
}

QPointF TileCache::latLonToWorldPixel(double lat, double lon, int zoom) {
    const int z = clampZoom(zoom);
    const double clamped_lat = clampLat(lat);
    const double norm_lon = normalizeLon(lon);
    const double map_size = static_cast<double>(kTileSizePx) * std::ldexp(1.0, z);

    const double world_px = ((norm_lon + 180.0) / 360.0) * map_size;
    const double sin_lat = std::sin(clamped_lat * std::numbers::pi / 180.0);
    const double world_py =
        (0.5 - std::log((1.0 + sin_lat) / (1.0 - sin_lat)) / (4.0 * std::numbers::pi)) * map_size;
    return QPointF(world_px, world_py);
}

sar::geo::GeoPoint TileCache::worldPixelToLatLon(double px, double py, int zoom) {
    if (!std::isfinite(px) || !std::isfinite(py)) {
        return sar::geo::GeoPoint{0.0, 0.0};
    }

    const int z = clampZoom(zoom);
    const double map_size = static_cast<double>(kTileSizePx) * std::ldexp(1.0, z);

    const double clamped_px = std::clamp(px, 0.0, map_size);
    const double clamped_py = std::clamp(py, 0.0, map_size);

    const double lon = (clamped_px / map_size) * 360.0 - 180.0;
    const double y_norm = 0.5 - (clamped_py / map_size);
    const double lat_rad = std::atan(std::sinh(y_norm * 2.0 * std::numbers::pi));
    const double lat = clampLat(lat_rad * 180.0 / std::numbers::pi);
    return sar::geo::GeoPoint{lat, lon};
}

TileCoord TileCache::latLonToTile(double lat, double lon, int zoom) {
    const int z = clampZoom(zoom);
    const QPointF world_px = latLonToWorldPixel(lat, lon, z);
    const int max_idx = (1 << z) - 1;

    const int x = std::clamp(static_cast<int>(std::floor(world_px.x() / kTileSizePx)), 0, max_idx);
    const int y = std::clamp(static_cast<int>(std::floor(world_px.y() / kTileSizePx)), 0, max_idx);
    return TileCoord{z, x, y};
}

QList<TileCoord> TileCache::tilesForBounds(double min_lat, double min_lon,
                                           double max_lat, double max_lon, int zoom) {
    const int z = clampZoom(zoom);
    const double lat_lo = std::min(min_lat, max_lat);
    const double lat_hi = std::max(min_lat, max_lat);
    const double lon_lo = std::min(min_lon, max_lon);
    const double lon_hi = std::max(min_lon, max_lon);

    const TileCoord top_left = latLonToTile(lat_hi, lon_lo, z);
    const TileCoord bottom_right = latLonToTile(lat_lo, lon_hi, z);

    const int x_min = std::min(top_left.x, bottom_right.x);
    const int x_max = std::max(top_left.x, bottom_right.x);
    const int y_min = std::min(top_left.y, bottom_right.y);
    const int y_max = std::max(top_left.y, bottom_right.y);

    QList<TileCoord> coords;
    const qint64 width = static_cast<qint64>(x_max - x_min + 1);
    const qint64 height = static_cast<qint64>(y_max - y_min + 1);
    const qint64 count = std::min<qint64>(width * height, kMaxBoundsGridTiles);
    coords.reserve(static_cast<qsizetype>(count));

    for (int y = y_min; y <= y_max; ++y) {
        for (int x = x_min; x <= x_max; ++x) {
            if (coords.size() >= kMaxBoundsGridTiles) {
                return coords;
            }
            coords.append(TileCoord{z, x, y});
        }
    }
    return coords;
}

QString TileCache::tileUrl(TileProvider provider, const TileCoord& coord) {
    switch (provider) {
        case TileProvider::EsriSatellite:
            return QStringLiteral(
                       "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
                       "MapServer/tile/%1/%2/%3")
                .arg(coord.z)
                .arg(coord.y)
                .arg(coord.x);
        case TileProvider::OpenStreetMap:
            return QStringLiteral("https://tile.openstreetmap.org/%1/%2/%3.png")
                .arg(coord.z)
                .arg(coord.x)
                .arg(coord.y);
        case TileProvider::OpenTopoMap:
            return QStringLiteral("https://tile.opentopomap.org/%1/%2/%3.png")
                .arg(coord.z)
                .arg(coord.x)
                .arg(coord.y);
    }
    return {};
}

QString TileCache::providerKey(TileProvider provider) {
    switch (provider) {
        case TileProvider::EsriSatellite:
            return QStringLiteral("esri_satellite");
        case TileProvider::OpenStreetMap:
            return QStringLiteral("osm");
        case TileProvider::OpenTopoMap:
            return QStringLiteral("opentopomap");
    }
    return QStringLiteral("esri_satellite");
}

QString TileCache::providerName(TileProvider provider) {
    switch (provider) {
        case TileProvider::EsriSatellite:
            return QStringLiteral("Esri Uydu");
        case TileProvider::OpenStreetMap:
            return QStringLiteral("OpenStreetMap");
        case TileProvider::OpenTopoMap:
            return QStringLiteral("OpenTopoMap");
    }
    return QStringLiteral("Esri Uydu");
}

void TileCache::setStrictOffline(bool strict) {
    strict_offline_ = strict;
    if (strict_offline_) {
        abortAllNetworkReplies();
    }
}

bool TileCache::isStrictOffline() const noexcept {
    return strict_offline_;
}

void TileCache::setBaseUrlOverrideForTest(TileProvider provider, const QString& template_url) {
    const int key = static_cast<int>(provider);
    if (template_url.isEmpty()) {
        url_overrides_for_test_.remove(key);
    } else {
        url_overrides_for_test_.insert(key, template_url);
    }
}

bool TileCache::putTile(TileProvider provider, const TileCoord& coord, const QByteArray& bytes,
                        qint64 fetched_at_ms) {
    if (bytes.isEmpty()) {
        return false;
    }

    QPixmap pixmap;
    if (!pixmap.loadFromData(bytes)) {
        return false;
    }

    if (!is_open_ && !open()) {
        return false;
    }

    const qint64 ts = (fetched_at_ms >= 0) ? fetched_at_ms : QDateTime::currentMSecsSinceEpoch();
    const QString prov_key = providerKey(provider);

    bool ok = false;
    {
        QSqlQuery query(db_);
        query.prepare(QStringLiteral(
            "INSERT OR REPLACE INTO tiles (provider, z, x, y, fetched_at, image) "
            "VALUES (?, ?, ?, ?, ?, ?);"));
        query.addBindValue(prov_key);
        query.addBindValue(coord.z);
        query.addBindValue(coord.x);
        query.addBindValue(coord.y);
        query.addBindValue(ts);
        query.addBindValue(bytes);
        ok = query.exec();
    }

    if (ok) {
        ram_cache_.insert(makeCacheKey(provider, coord), new QPixmap(pixmap));
    }
    return ok;
}

std::optional<QPixmap> TileCache::getTile(TileProvider provider, const TileCoord& coord) {
    const QString key = makeCacheKey(provider, coord);
    if (const QPixmap* cached = ram_cache_.object(key); cached != nullptr) {
        return *cached;
    }

    if (!is_open_ && !open()) {
        return std::nullopt;
    }

    QByteArray image_bytes;
    {
        QSqlQuery query(db_);
        query.prepare(QStringLiteral(
            "SELECT image FROM tiles WHERE provider = ? AND z = ? AND x = ? AND y = ?;"));
        query.addBindValue(providerKey(provider));
        query.addBindValue(coord.z);
        query.addBindValue(coord.x);
        query.addBindValue(coord.y);
        if (query.exec() && query.next()) {
            image_bytes = query.value(0).toByteArray();
        }
    }

    if (!image_bytes.isEmpty()) {
        QPixmap pixmap;
        if (pixmap.loadFromData(image_bytes)) {
            ram_cache_.insert(key, new QPixmap(pixmap));
            return pixmap;
        }
    }

    if (strict_offline_) {
        return std::nullopt;
    }

    get_tile_keys_.insert(key);
    enqueueDownload(provider, coord);
    return std::nullopt;
}

int TileCache::prefetchTiles(TileProvider provider, const QList<TileCoord>& coords) {
    if (strict_offline_) {
        emit prefetchFinished(0, 0);
        return 0;
    }

    if (!is_open_ && !open()) {
        emit prefetchFinished(0, 0);
        return 0;
    }

    cancelPrefetch();

    QList<TileCoord> missing;
    missing.reserve(coords.size());

    for (const TileCoord& coord : coords) {
        const QString key = makeCacheKey(provider, coord);
        if (prefetch_keys_.contains(key)) {
            continue;
        }
        if (!hasTileInStorage(provider, coord)) {
            prefetch_keys_.insert(key);
            missing.append(coord);
        }
    }

    if (missing.isEmpty()) {
        emit prefetchFinished(0, 0);
        return 0;
    }

    prefetch_total_ = static_cast<int>(missing.size());
    prefetch_done_ = 0;
    prefetch_succeeded_ = 0;
    prefetch_failed_ = 0;

    for (const TileCoord& coord : missing) {
        enqueueDownload(provider, coord);
    }

    return prefetch_total_;
}

void TileCache::cancelPrefetch() {
    if (prefetch_keys_.isEmpty() && prefetch_total_ == 0) {
        return;
    }

    const QSet<QString> cancelled_keys = prefetch_keys_;
    prefetch_keys_.clear();
    prefetch_total_ = 0;
    prefetch_done_ = 0;
    prefetch_succeeded_ = 0;
    prefetch_failed_ = 0;

    std::deque<DownloadJob> kept;
    for (const DownloadJob& job : pending_queue_) {
        const QString key = makeCacheKey(job.provider, job.coord);
        if (cancelled_keys.contains(key) && !get_tile_keys_.contains(key)) {
            queued_keys_.remove(key);
        } else {
            kept.push_back(job);
        }
    }
    pending_queue_ = std::move(kept);

    const QList<QNetworkReply*> replies = active_replies_.keys();
    for (QNetworkReply* reply : replies) {
        if (reply == nullptr) {
            continue;
        }
        const QString key = active_replies_.value(reply);
        if (cancelled_keys.contains(key) && !get_tile_keys_.contains(key)) {
            reply->disconnect(this);
            active_replies_.remove(reply);
            inflight_keys_.remove(key);
            if (active_requests_ > 0) {
                --active_requests_;
            }
            reply->abort();
            reply->deleteLater();
        }
    }

    pumpDownloadQueue();
}

int TileCache::networkRequestCount() const noexcept {
    return network_request_count_;
}

QString TileCache::makeCacheKey(TileProvider provider, const TileCoord& coord) {
    return QStringLiteral("%1/%2/%3/%4")
        .arg(providerKey(provider))
        .arg(coord.z)
        .arg(coord.x)
        .arg(coord.y);
}

QString TileCache::resolveTileUrl(TileProvider provider, const TileCoord& coord) const {
    const QString override_tpl = url_overrides_for_test_.value(static_cast<int>(provider));
    if (!override_tpl.isEmpty()) {
        QString url = override_tpl;
        url.replace(QStringLiteral("{z}"), QString::number(coord.z));
        url.replace(QStringLiteral("{x}"), QString::number(coord.x));
        url.replace(QStringLiteral("{y}"), QString::number(coord.y));
        return url;
    }
    return tileUrl(provider, coord);
}

bool TileCache::hasTileInStorage(TileProvider provider, const TileCoord& coord) {
    const QString key = makeCacheKey(provider, coord);
    if (ram_cache_.contains(key)) {
        return true;
    }
    if (!is_open_) {
        return false;
    }

    QSqlQuery query(db_);
    query.prepare(QStringLiteral(
        "SELECT 1 FROM tiles WHERE provider = ? AND z = ? AND x = ? AND y = ? LIMIT 1;"));
    query.addBindValue(providerKey(provider));
    query.addBindValue(coord.z);
    query.addBindValue(coord.x);
    query.addBindValue(coord.y);
    return query.exec() && query.next();
}

void TileCache::enqueueDownload(TileProvider provider, const TileCoord& coord) {
    if (strict_offline_) {
        return;
    }

    const QString key = makeCacheKey(provider, coord);
    if (inflight_keys_.contains(key) || queued_keys_.contains(key)) {
        return;
    }

    queued_keys_.insert(key);
    pending_queue_.push_back(DownloadJob{provider, coord});
    pumpDownloadQueue();
}

void TileCache::pumpDownloadQueue() {
    if (strict_offline_) {
        return;
    }

    while (active_requests_ < kMaxConcurrentRequests && !pending_queue_.empty()) {
        const DownloadJob job = pending_queue_.front();
        pending_queue_.pop_front();
        const QString key = makeCacheKey(job.provider, job.coord);
        queued_keys_.remove(key);

        if (inflight_keys_.contains(key)) {
            continue;
        }

        ensureNetworkManager();
        inflight_keys_.insert(key);
        ++active_requests_;
        ++network_request_count_;

        QNetworkRequest request{QUrl(resolveTileUrl(job.provider, job.coord))};
        request.setHeader(QNetworkRequest::UserAgentHeader, QByteArray(kUserAgent));
        request.setAttribute(QNetworkRequest::CacheLoadControlAttribute,
                             QNetworkRequest::PreferNetwork);

        QNetworkReply* reply = nam_->get(request);
        active_replies_.insert(reply, key);
        connect(reply, &QNetworkReply::finished, this, [this, reply, job, key]() {
            handleReplyFinished(reply, job, key);
        });
    }
}

void TileCache::ensureNetworkManager() {
    if (nam_ == nullptr) {
        nam_ = new QNetworkAccessManager(this);
    }
}

void TileCache::handleReplyFinished(QNetworkReply* reply, const DownloadJob& job, const QString& key) {
    if (reply == nullptr) {
        return;
    }

    active_replies_.remove(reply);
    inflight_keys_.remove(key);
    get_tile_keys_.remove(key);
    if (active_requests_ > 0) {
        --active_requests_;
    }

    bool stored = false;
    if (reply->error() == QNetworkReply::NoError) {
        const QVariant status_attr = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute);
        const int status_code = status_attr.isValid() ? status_attr.toInt() : 200;
        if (status_code >= 200 && status_code < 300) {
            const QByteArray payload = reply->readAll();
            if (putTile(job.provider, job.coord, payload)) {
                stored = true;
                emit tileReady(job.provider, job.coord);
            }
        }
    }

    reply->deleteLater();

    const bool was_prefetch = prefetch_keys_.remove(key);
    if (was_prefetch && prefetch_total_ > 0) {
        ++prefetch_done_;
        if (stored) {
            ++prefetch_succeeded_;
        } else {
            ++prefetch_failed_;
        }
        emit prefetchProgress(prefetch_done_, prefetch_total_);
        if (prefetch_done_ >= prefetch_total_) {
            const int ok_count = prefetch_succeeded_;
            const int fail_count = prefetch_failed_;
            prefetch_keys_.clear();
            prefetch_total_ = 0;
            prefetch_done_ = 0;
            prefetch_succeeded_ = 0;
            prefetch_failed_ = 0;
            emit prefetchFinished(ok_count, fail_count);
        }
    }

    pumpDownloadQueue();
}

void TileCache::abortAllNetworkReplies() {
    pending_queue_.clear();
    queued_keys_.clear();
    get_tile_keys_.clear();
    prefetch_keys_.clear();
    prefetch_total_ = 0;
    prefetch_done_ = 0;
    prefetch_succeeded_ = 0;
    prefetch_failed_ = 0;

    const QList<QNetworkReply*> replies = active_replies_.keys();
    for (QNetworkReply* reply : replies) {
        if (reply != nullptr) {
            reply->disconnect(this);
            reply->abort();
            reply->deleteLater();
        }
    }
    active_replies_.clear();
    inflight_keys_.clear();
    active_requests_ = 0;
}

} // namespace sar::gcs
