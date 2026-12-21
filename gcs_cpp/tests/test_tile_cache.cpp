#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include <QBuffer>
#include <QCoreApplication>
#include <QHash>
#include <QImage>
#include <QSignalSpy>
#include <QString>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTest>
#include <QtGlobal>

#include "core/map/tile_cache.hpp"

namespace {

using sar::gcs::TileCache;
using sar::gcs::TileCoord;
using sar::gcs::TileProvider;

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

QByteArray makeTestPngBytes() {
    QImage img(4, 4, QImage::Format_RGB32);
    img.fill(Qt::darkGreen);
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    return bytes;
}

class LoopbackTileServer final : public QObject {
public:
    explicit LoopbackTileServer(QByteArray png_bytes, QObject* parent = nullptr)
        : QObject(parent),
          png_bytes_(std::move(png_bytes)) {
        connect(&server_, &QTcpServer::newConnection, this, [this]() {
            while (QTcpSocket* sock = server_.nextPendingConnection()) {
                buffers_.insert(sock, QByteArray{});
                connect(sock, &QTcpSocket::readyRead, this, [this, sock]() {
                    buffers_[sock].append(sock->readAll());
                    if (buffers_[sock].contains("\r\n\r\n")) {
                        ++request_count_;
                        if (hold_responses_) {
                            held_sockets_.append(sock);
                        } else {
                            sendPngResponse(sock);
                        }
                    }
                });
                connect(sock, &QTcpSocket::disconnected, this, [this, sock]() {
                    buffers_.remove(sock);
                    held_sockets_.removeAll(sock);
                    sock->deleteLater();
                });
            }
        });
    }

    [[nodiscard]] bool start() {
        return server_.listen(QHostAddress::LocalHost, 0);
    }

    [[nodiscard]] quint16 port() const noexcept {
        return server_.serverPort();
    }

    void setHoldResponses(bool hold) {
        hold_responses_ = hold;
    }

    [[nodiscard]] int requestCount() const noexcept {
        return request_count_;
    }

    [[nodiscard]] int heldCount() const noexcept {
        return static_cast<int>(held_sockets_.size());
    }

    void releaseAll() {
        const QList<QTcpSocket*> sockets = held_sockets_;
        held_sockets_.clear();
        for (QTcpSocket* sock : sockets) {
            if (sock != nullptr && sock->state() == QAbstractSocket::ConnectedState) {
                sendPngResponse(sock);
            }
        }
    }

private:
    void sendPngResponse(QTcpSocket* sock) {
        const QByteArray header =
            QByteArrayLiteral("HTTP/1.1 200 OK\r\n"
                              "Content-Type: image/png\r\n"
                              "Content-Length: ") +
            QByteArray::number(png_bytes_.size()) +
            QByteArrayLiteral("\r\nConnection: close\r\n\r\n");
        sock->write(header);
        sock->write(png_bytes_);
        sock->flush();
        sock->disconnectFromHost();
    }

    QTcpServer server_;
    QByteArray png_bytes_;
    QHash<QTcpSocket*, QByteArray> buffers_;
    QList<QTcpSocket*> held_sockets_;
    bool hold_responses_{false};
    int request_count_{0};
};

TEST(TileCacheTest, ComputesWebMercatorCoordinatesForDefaultHome) {
    EXPECT_DOUBLE_EQ(TileCache::kDefaultHomeLat, 40.905125);
    EXPECT_DOUBLE_EQ(TileCache::kDefaultHomeLon, 29.277744);
    EXPECT_EQ(TileCache::kDefaultZoom, 16);

    const QPointF world_px =
        TileCache::latLonToWorldPixel(TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon, 16);
    const sar::geo::GeoPoint roundtrip =
        TileCache::worldPixelToLatLon(world_px.x(), world_px.y(), 16);

    EXPECT_NEAR(roundtrip.lat_deg, TileCache::kDefaultHomeLat, 1e-4);
    EXPECT_NEAR(roundtrip.lon_deg, TileCache::kDefaultHomeLon, 1e-4);

    const TileCoord home_tile =
        TileCache::latLonToTile(TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon, 16);
    EXPECT_EQ(home_tile.z, 16);
    EXPECT_GE(home_tile.x, 0);
    EXPECT_LT(home_tile.x, 1 << 16);
    EXPECT_GE(home_tile.y, 0);
    EXPECT_LT(home_tile.y, 1 << 16);
    EXPECT_EQ(home_tile.x, 38097);

    // Zoom clamping & extreme lat safety
    const TileCoord clamped_low = TileCache::latLonToTile(90.0, -180.0, 0);
    EXPECT_EQ(clamped_low.z, TileCache::kMinZoom);
    EXPECT_EQ(clamped_low.x, 0);
    EXPECT_EQ(clamped_low.y, 0);

    const TileCoord clamped_high = TileCache::latLonToTile(-90.0, 180.0, 25);
    EXPECT_EQ(clamped_high.z, TileCache::kMaxZoom);
    EXPECT_EQ(clamped_high.x, (1 << TileCache::kMaxZoom) - 1);
    EXPECT_EQ(clamped_high.y, (1 << TileCache::kMaxZoom) - 1);

    const QList<TileCoord> grid =
        TileCache::tilesForBounds(40.900, 29.270, 40.910, 29.285, 16);
    EXPECT_FALSE(grid.isEmpty());
    EXPECT_TRUE(grid.contains(home_tile));

    // Order-insensitive min/max bounds
    const QList<TileCoord> reversed_grid =
        TileCache::tilesForBounds(40.910, 29.285, 40.900, 29.270, 16);
    EXPECT_EQ(grid, reversed_grid);

    // Provider metadata and {y}/{x} vs {x}/{y} URL format
    const TileCoord sample{16, 38097, 24675};
    EXPECT_EQ(TileCache::providerKey(TileProvider::EsriSatellite), QStringLiteral("esri_satellite"));
    EXPECT_EQ(TileCache::providerName(TileProvider::EsriSatellite), QStringLiteral("Esri Uydu"));
    EXPECT_EQ(
        TileCache::tileUrl(TileProvider::EsriSatellite, sample),
        QStringLiteral("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/16/24675/38097"));

    EXPECT_EQ(TileCache::providerKey(TileProvider::OpenStreetMap), QStringLiteral("osm"));
    EXPECT_EQ(TileCache::providerName(TileProvider::OpenStreetMap), QStringLiteral("OpenStreetMap"));
    EXPECT_EQ(
        TileCache::tileUrl(TileProvider::OpenStreetMap, sample),
        QStringLiteral("https://tile.openstreetmap.org/16/38097/24675.png"));

    EXPECT_EQ(TileCache::providerKey(TileProvider::OpenTopoMap), QStringLiteral("opentopomap"));
    EXPECT_EQ(TileCache::providerName(TileProvider::OpenTopoMap), QStringLiteral("OpenTopoMap"));
    EXPECT_EQ(
        TileCache::tileUrl(TileProvider::OpenTopoMap, sample),
        QStringLiteral("https://tile.opentopomap.org/16/38097/24675.png"));
}

TEST(TileCacheTest, PersistsTilesInSqliteAndCache) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("nested/tiles.sqlite"));

    const QByteArray png_bytes = makeTestPngBytes();
    ASSERT_FALSE(png_bytes.isEmpty());
    const TileCoord home_tile =
        TileCache::latLonToTile(TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon, 16);

    {
        TileCache cache(db_path);
        ASSERT_TRUE(cache.open());
        EXPECT_TRUE(cache.isOpen());
        cache.setStrictOffline(true);

        EXPECT_TRUE(cache.putTile(TileProvider::EsriSatellite, home_tile, png_bytes, 1700000000000LL));
        const auto hit = cache.getTile(TileProvider::EsriSatellite, home_tile);
        ASSERT_TRUE(hit.has_value());
        EXPECT_EQ(hit->size(), QSize(4, 4));
        cache.close();
        EXPECT_FALSE(cache.isOpen());
    }

    {
        TileCache reopened(db_path);
        reopened.setStrictOffline(true);
        ASSERT_TRUE(reopened.open());
        const auto hit = reopened.getTile(TileProvider::EsriSatellite, home_tile);
        ASSERT_TRUE(hit.has_value());
        EXPECT_EQ(hit->size(), QSize(4, 4));

        // Different provider must miss
        const auto other = reopened.getTile(TileProvider::OpenStreetMap, home_tile);
        EXPECT_FALSE(other.has_value());
        reopened.close();
    }
}

TEST(TileCacheTest, StrictOfflineNeverIssuesNetworkRequests) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("strict_offline.sqlite"));

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(true);
    EXPECT_TRUE(cache.isStrictOffline());

    const auto missing = cache.getTile(TileProvider::EsriSatellite, TileCoord{16, 100, 200});
    EXPECT_FALSE(missing.has_value());
    EXPECT_EQ(cache.networkRequestCount(), 0);

    QSignalSpy finished_spy(&cache, &TileCache::prefetchFinished);
    const QList<TileCoord> coords{
        TileCoord{16, 1, 1},
        TileCoord{16, 1, 2},
        TileCoord{16, 2, 1},
        TileCoord{16, 2, 2},
    };
    const int queued = cache.prefetchTiles(TileProvider::OpenStreetMap, coords);
    EXPECT_EQ(queued, 0);
    EXPECT_EQ(cache.networkRequestCount(), 0);
    EXPECT_EQ(finished_spy.count(), 1);
    if (finished_spy.count() == 1) {
        EXPECT_EQ(finished_spy.at(0).at(0).toInt(), 0);
        EXPECT_EQ(finished_spy.at(0).at(1).toInt(), 0);
    }

    cache.close();
}

TEST(TileCacheTest, RepeatedOpenCloseEmitsZeroQtSqlWarnings) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("cycle_tiles.sqlite"));
    const QByteArray png_bytes = makeTestPngBytes();
    const TileCoord coord{16, 38097, 24675};

    ScopedMessageCapture capture;
    {
        TileCache cache(db_path);
        ASSERT_TRUE(cache.open());
        EXPECT_TRUE(cache.putTile(TileProvider::OpenStreetMap, coord, png_bytes, 100));
        cache.close();

        ASSERT_TRUE(cache.open());
        EXPECT_TRUE(cache.getTile(TileProvider::OpenStreetMap, coord).has_value());
        cache.close();
    }

    for (const QString& msg : capture.messages) {
        EXPECT_FALSE(msg.contains(QStringLiteral("removeDatabase"), Qt::CaseInsensitive))
            << msg.toStdString();
        EXPECT_FALSE(msg.contains(QStringLiteral("still in use"), Qt::CaseInsensitive))
            << msg.toStdString();
    }
    EXPECT_TRUE(capture.messages.empty());
}

TEST(TileCacheTest, PrefetchFinishesWhenOverlappingWithGetTile) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("overlap_tiles.sqlite"));

    const QByteArray png_bytes = makeTestPngBytes();
    LoopbackTileServer server(png_bytes);
    ASSERT_TRUE(server.start());
    server.setHoldResponses(true);

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(false);
    cache.setBaseUrlOverrideForTest(
        TileProvider::EsriSatellite,
        QStringLiteral("http://127.0.0.1:%1/tile/{z}/{y}/{x}.png").arg(server.port()));

    const TileCoord tile_a{16, 38097, 24675};
    const TileCoord tile_b{16, 38098, 24675};

    // Start getTile for A first; server holds response so A stays in-flight
    EXPECT_FALSE(cache.getTile(TileProvider::EsriSatellite, tile_a).has_value());
    ASSERT_TRUE(QTest::qWaitFor([&]() { return server.heldCount() == 1; }, 2000));

    QSignalSpy finished_spy(&cache, &TileCache::prefetchFinished);
    const int queued = cache.prefetchTiles(TileProvider::EsriSatellite, {tile_a, tile_b});
    EXPECT_EQ(queued, 2);

    // Wait until tile B's request also arrives at the loopback server (no duplicate request for A)
    ASSERT_TRUE(QTest::qWaitFor([&]() { return server.heldCount() == 2; }, 2000));
    EXPECT_EQ(cache.networkRequestCount(), 2);
    EXPECT_EQ(server.requestCount(), 2);

    server.setHoldResponses(false);
    server.releaseAll();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return finished_spy.count() == 1; }, 2000));
    EXPECT_EQ(finished_spy.at(0).at(0).toInt(), 2);
    EXPECT_EQ(finished_spy.at(0).at(1).toInt(), 0);

    cache.setStrictOffline(true);
    EXPECT_TRUE(cache.getTile(TileProvider::EsriSatellite, tile_a).has_value());
    EXPECT_TRUE(cache.getTile(TileProvider::EsriSatellite, tile_b).has_value());
    cache.close();
}

TEST(TileCacheTest, CancelPrefetchFollowedByNewPrefetchDoesNotLeakState) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("cancel_restart_tiles.sqlite"));

    const QByteArray png_bytes = makeTestPngBytes();
    LoopbackTileServer server(png_bytes);
    ASSERT_TRUE(server.start());
    server.setHoldResponses(true);

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(false);
    cache.setBaseUrlOverrideForTest(
        TileProvider::EsriSatellite,
        QStringLiteral("http://127.0.0.1:%1/tile/{z}/{y}/{x}.png").arg(server.port()));

    const TileCoord tile_a{16, 38097, 24675};
    const TileCoord tile_b{16, 38098, 24675};
    const TileCoord tile_c{16, 38099, 24675};
    const TileCoord tile_d{16, 38100, 24675};

    QSignalSpy finished_spy(&cache, &TileCache::prefetchFinished);
    EXPECT_EQ(cache.prefetchTiles(TileProvider::EsriSatellite, {tile_a, tile_b}), 2);
    ASSERT_TRUE(QTest::qWaitFor([&]() { return server.heldCount() == 2; }, 2000));

    // Cancel first batch and immediately start second batch
    cache.cancelPrefetch();
    EXPECT_EQ(finished_spy.count(), 0);

    EXPECT_EQ(cache.prefetchTiles(TileProvider::EsriSatellite, {tile_c, tile_d}), 2);
    ASSERT_TRUE(QTest::qWaitFor([&]() { return server.requestCount() >= 4; }, 2000));

    server.setHoldResponses(false);
    server.releaseAll();

    ASSERT_TRUE(QTest::qWaitFor([&]() { return finished_spy.count() == 1; }, 2000));
    // Give event loop extra time to confirm no stale signal arrives from cancelled batch
    QTest::qWait(50);
    EXPECT_EQ(finished_spy.count(), 1);
    EXPECT_EQ(finished_spy.at(0).at(0).toInt(), 2);
    EXPECT_EQ(finished_spy.at(0).at(1).toInt(), 0);

    cache.setStrictOffline(true);
    EXPECT_TRUE(cache.getTile(TileProvider::EsriSatellite, tile_c).has_value());
    EXPECT_TRUE(cache.getTile(TileProvider::EsriSatellite, tile_d).has_value());
    cache.close();
}

} // namespace
