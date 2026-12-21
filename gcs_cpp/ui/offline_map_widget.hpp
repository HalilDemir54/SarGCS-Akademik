#pragma once

#include <deque>
#include <functional>

#include <QList>
#include <QPointF>
#include <QPointer>
#include <QSize>
#include <QWidget>

#include "core/map/tile_cache.hpp"
#include "core/mavlink/mission_manager.hpp"
#include "core/mavlink/vehicle_state.hpp"
#include "sar_protocol/types.hpp"

class QComboBox;
class QContextMenuEvent;
class QFrame;
class QLabel;
class QMouseEvent;
class QPainter;
class QPaintEvent;
class QPushButton;
class QResizeEvent;
class QWheelEvent;

namespace sar::gcs {

struct MapBounds {
    double min_lat{0.0};
    double min_lon{0.0};
    double max_lat{0.0};
    double max_lon{0.0};
};

using TilePrefetchBounds = MapBounds;

struct MapProjection {
    std::function<QPointF(const sar::geo::GeoPoint&)> geoToScreen;
    std::function<sar::geo::GeoPoint(const QPointF&)> screenToGeo;
    int zoom{TileCache::kDefaultZoom};
};

class IMapOverlay {
public:
    virtual ~IMapOverlay() = default;
    virtual void paint(QPainter& painter, const MapProjection& proj) = 0;
    virtual bool handleClick(const QPointF& screen_pos, const sar::geo::GeoPoint& geo_pos) = 0;
};

/// Pure C++20 QPainter Slippy-Tile map centered on default home with offline-first
/// tile caching, 1-click layer switching, UAV/trail/mission/geofence layers,
/// and IMapOverlay extension hooks.
class OfflineMapWidget final : public QWidget {
    Q_OBJECT

public:
    explicit OfflineMapWidget(TileCache* tile_cache = nullptr, QWidget* parent = nullptr);

    void setCenter(const sar::geo::GeoPoint& center, int zoom);
    void setCenter(const sar::geo::GeoPoint& center);
    [[nodiscard]] sar::geo::GeoPoint center() const noexcept;
    [[nodiscard]] int zoom() const noexcept;

    void setProvider(TileProvider provider);
    [[nodiscard]] TileProvider provider() const noexcept;
    void setPersistSettings(bool enabled);

    void updateVehicle(const VehicleState& state);
    void clearTrail();
    void setMissionItems(const QList<MissionItem>& items);
    void setGeofence(const sar::geo::GeoPoint& home, const GeofenceConfig& config);
    void setWaypointEditMode(bool enabled);
    [[nodiscard]] bool waypointEditMode() const noexcept;

    void addOverlay(IMapOverlay* overlay);
    void removeOverlay(IMapOverlay* overlay);
    [[nodiscard]] MapProjection currentProjection() const;
    [[nodiscard]] MapBounds visibleBounds() const;

    [[nodiscard]] QSize minimumSizeHint() const override;
    [[nodiscard]] QSize sizeHint() const override;

signals:
    void providerChanged(TileProvider provider);
    void waypointClicked(double lat, double lon);
    void guidedTargetRequested(double lat, double lon);

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void contextMenuEvent(QContextMenuEvent* event) override;

private:
    [[nodiscard]] bool canPersistSettings() const;
    void loadPersistedProvider();
    void savePersistedProvider() const;
    void updateHudControls();
    void centerOnVehicleOrDefault();

    void drawTiles(QPainter& painter, const QPointF& world_center);
    void drawGeofence(QPainter& painter, const MapProjection& proj) const;
    void drawTrail(QPainter& painter, const MapProjection& proj) const;
    void drawMission(QPainter& painter, const MapProjection& proj) const;
    void drawVehicleIcon(QPainter& painter, const MapProjection& proj) const;
    void drawScaleBar(QPainter& painter) const;

    QPointer<TileCache> tile_cache_;
    sar::geo::GeoPoint center_{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon};
    int zoom_{TileCache::kDefaultZoom};
    TileProvider provider_{TileProvider::EsriSatellite};
    bool persist_settings_{true};

    VehicleState vehicle_state_{};
    bool has_vehicle_update_{false};
    std::deque<sar::geo::GeoPoint> trail_;

    QList<MissionItem> mission_items_;
    sar::geo::GeoPoint geofence_home_{};
    GeofenceConfig geofence_{};
    bool waypoint_edit_mode_{false};
    QList<IMapOverlay*> overlays_;

    bool left_pressed_{false};
    bool is_panning_{false};
    QPointF press_pos_{};
    QPointF last_pan_pos_{};

    QFrame* hud_panel_{nullptr};
    QComboBox* layer_combo_{nullptr};
    QPushButton* center_uav_button_{nullptr};
    QLabel* zoom_label_{nullptr};
};

} // namespace sar::gcs
