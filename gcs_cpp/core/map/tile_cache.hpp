#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include <QByteArray>
#include <QCache>
#include <QHash>
#include <QList>
#include <QMetaType>
#include <QObject>
#include <QPixmap>
#include <QPointF>
#include <QSet>
#include <QSqlDatabase>
#include <QString>

#include "sar_protocol/types.hpp"

class QNetworkAccessManager;
class QNetworkReply;

namespace sar::gcs {

enum class TileProvider : std::uint8_t {
    EsriSatellite = 0,
    OpenStreetMap = 1,
    OpenTopoMap = 2
};

struct TileCoord {
    int z{16};
    int x{0};
    int y{0};

    [[nodiscard]] bool operator==(const TileCoord&) const noexcept = default;
};

/// Offline-first Web Mercator (EPSG:3857) tile cache backed by RAM LRU (QCache)
/// and SQLite (tiles.sqlite), with concurrency-capped async HTTP fetching.
class TileCache final : public QObject {
    Q_OBJECT

public:
    static constexpr double kDefaultHomeLat = 40.905125;
    static constexpr double kDefaultHomeLon = 29.277744;
    static constexpr int kDefaultZoom = 16;
    static constexpr int kMinZoom = 2;
    static constexpr int kMaxZoom = 19;
    static constexpr int kTileSizePx = 256;

    explicit TileCache(QString db_path = QStringLiteral("data/map_tiles/tiles.sqlite"),
                       QObject* parent = nullptr);
    ~TileCache() override;

    [[nodiscard]] bool open();
    void close();
    [[nodiscard]] bool isOpen() const noexcept;

    [[nodiscard]] static QPointF latLonToWorldPixel(double lat, double lon, int zoom);
    [[nodiscard]] static sar::geo::GeoPoint worldPixelToLatLon(double px, double py, int zoom);
    [[nodiscard]] static TileCoord latLonToTile(double lat, double lon, int zoom);
    [[nodiscard]] static QList<TileCoord> tilesForBounds(double min_lat, double min_lon,
                                                         double max_lat, double max_lon, int zoom);
    [[nodiscard]] static QString tileUrl(TileProvider provider, const TileCoord& coord);
    [[nodiscard]] static QString providerKey(TileProvider provider);
    [[nodiscard]] static QString providerName(TileProvider provider);

    void setStrictOffline(bool strict);
    [[nodiscard]] bool isStrictOffline() const noexcept;
    void setBaseUrlOverrideForTest(TileProvider provider, const QString& template_url);

    bool putTile(TileProvider provider, const TileCoord& coord, const QByteArray& bytes,
                 qint64 fetched_at_ms = -1);
    [[nodiscard]] std::optional<QPixmap> getTile(TileProvider provider, const TileCoord& coord);
    int prefetchTiles(TileProvider provider, const QList<TileCoord>& coords);
    void cancelPrefetch();

    [[nodiscard]] int networkRequestCount() const noexcept;

signals:
    void tileReady(TileProvider provider, const TileCoord& coord);
    void prefetchProgress(int done, int total);
    void prefetchFinished(int succeeded, int failed);

private:
    struct DownloadJob {
        TileProvider provider{TileProvider::EsriSatellite};
        TileCoord coord{};
    };

    [[nodiscard]] static QString makeCacheKey(TileProvider provider, const TileCoord& coord);
    [[nodiscard]] QString resolveTileUrl(TileProvider provider, const TileCoord& coord) const;
    [[nodiscard]] bool hasTileInStorage(TileProvider provider, const TileCoord& coord);
    void enqueueDownload(TileProvider provider, const TileCoord& coord);
    void pumpDownloadQueue();
    void ensureNetworkManager();
    void handleReplyFinished(QNetworkReply* reply, const DownloadJob& job, const QString& key);
    void abortAllNetworkReplies();

    QString db_path_;
    QString conn_name_;
    QSqlDatabase db_;
    bool is_open_{false};
    bool strict_offline_{false};

    QCache<QString, QPixmap> ram_cache_{256};

    QHash<int, QString> url_overrides_for_test_;
    QNetworkAccessManager* nam_{nullptr};
    std::deque<DownloadJob> pending_queue_;
    QSet<QString> queued_keys_;
    QSet<QString> inflight_keys_;
    QSet<QString> get_tile_keys_;
    QSet<QString> prefetch_keys_;
    QHash<QNetworkReply*, QString> active_replies_; // value: cache key
    int active_requests_{0};
    int network_request_count_{0};

    int prefetch_total_{0};
    int prefetch_done_{0};
    int prefetch_succeeded_{0};
    int prefetch_failed_{0};
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::TileProvider)
Q_DECLARE_METATYPE(sar::gcs::TileCoord)
