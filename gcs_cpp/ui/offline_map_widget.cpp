#include "ui/offline_map_widget.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include <QAction>
#include <QComboBox>
#include <QContextMenuEvent>
#include <QCoreApplication>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QPolygonF>
#include <QPushButton>
#include <QResizeEvent>
#include <QSettings>
#include <QSignalBlocker>
#include <QWheelEvent>

#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

constexpr double kMaxMercatorLat = 85.05112878;
constexpr double kEarthEquatorialMetersPerPxZ0 = 156543.03392;
constexpr double kPanThresholdPx = 4.0;
constexpr std::size_t kMaxTrailPoints = 4096;
constexpr char kSettingsProviderKey[] = "map/provider";

[[nodiscard]] bool isValidCoordinate(const sar::geo::GeoPoint& pt) noexcept {
    if (!std::isfinite(pt.lat_deg) || !std::isfinite(pt.lon_deg)) {
        return false;
    }
    if (pt.lat_deg < -90.0 || pt.lat_deg > 90.0 || pt.lon_deg < -180.0 || pt.lon_deg > 180.0) {
        return false;
    }
    return std::abs(pt.lat_deg) > 1e-6 || std::abs(pt.lon_deg) > 1e-6;
}

[[nodiscard]] sar::geo::GeoPoint clampCenter(const sar::geo::GeoPoint& pt) noexcept {
    const double lat = std::isfinite(pt.lat_deg)
                           ? std::clamp(pt.lat_deg, -kMaxMercatorLat, kMaxMercatorLat)
                           : TileCache::kDefaultHomeLat;
    double lon = std::isfinite(pt.lon_deg) ? pt.lon_deg : TileCache::kDefaultHomeLon;
    if (lon < -180.0 || lon > 180.0) {
        lon = std::fmod(lon + 180.0, 360.0);
        if (lon < 0.0) {
            lon += 360.0;
        }
        lon -= 180.0;
    }
    return sar::geo::GeoPoint{lat, lon};
}

[[nodiscard]] double metersPerPixelAtLat(double lat_deg, int zoom) noexcept {
    const double clamped_lat = std::clamp(lat_deg, -kMaxMercatorLat, kMaxMercatorLat);
    const double cos_lat = std::max(0.01, std::cos(clamped_lat * std::numbers::pi / 180.0));
    return (kEarthEquatorialMetersPerPxZ0 * cos_lat) / std::ldexp(1.0, zoom);
}

[[nodiscard]] bool parseProviderKey(const QString& key, TileProvider& out_provider) {
    if (key == TileCache::providerKey(TileProvider::EsriSatellite)) {
        out_provider = TileProvider::EsriSatellite;
        return true;
    }
    if (key == TileCache::providerKey(TileProvider::OpenStreetMap)) {
        out_provider = TileProvider::OpenStreetMap;
        return true;
    }
    if (key == TileCache::providerKey(TileProvider::OpenTopoMap)) {
        out_provider = TileProvider::OpenTopoMap;
        return true;
    }
    return false;
}

} // namespace

OfflineMapWidget::OfflineMapWidget(TileCache* tile_cache, QWidget* parent)
    : QWidget(parent)
    , tile_cache_(tile_cache) {
    qRegisterMetaType<TileProvider>("sar::gcs::TileProvider");
    setMinimumSize(minimumSizeHint());
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setFocusPolicy(Qt::StrongFocus);
    setCursor(Qt::OpenHandCursor);

    hud_panel_ = new QFrame(this);
    hud_panel_->setObjectName(QStringLiteral("mapHudPanel"));
    hud_panel_->setCursor(Qt::ArrowCursor);
    hud_panel_->setAttribute(Qt::WA_NoMousePropagation, true);
    hud_panel_->setStyleSheet(QStringLiteral(
        "#mapHudPanel {"
        "  background-color: rgba(18, 18, 18, 232);"
        "  border: 1px solid #363636;"
        "  border-radius: 2px;"
        "}"));

    auto* hud_layout = new QHBoxLayout(hud_panel_);
    hud_layout->setContentsMargins(6, 5, 6, 5);
    hud_layout->setSpacing(6);

    layer_combo_ = new QComboBox(hud_panel_);
    layer_combo_->setObjectName(QStringLiteral("layerCombo"));
    layer_combo_->addItem(TileCache::providerName(TileProvider::EsriSatellite),
                          QVariant::fromValue(TileProvider::EsriSatellite));
    layer_combo_->addItem(TileCache::providerName(TileProvider::OpenStreetMap),
                          QVariant::fromValue(TileProvider::OpenStreetMap));
    layer_combo_->addItem(TileCache::providerName(TileProvider::OpenTopoMap),
                          QVariant::fromValue(TileProvider::OpenTopoMap));

    center_uav_button_ = new QPushButton(QStringLiteral("İHA'yı Ortala"), hud_panel_);
    center_uav_button_->setObjectName(QStringLiteral("centerUavButton"));

    zoom_label_ = new QLabel(hud_panel_);
    zoom_label_->setObjectName(QStringLiteral("zoomLabel"));
    zoom_label_->setProperty("tabular", true);
    zoom_label_->setStyleSheet(QStringLiteral(
        "color: #F0F0F0; padding: 2px 6px; border: 1px solid #363636;"
        "border-radius: 2px; background-color: #0E0E0E; font-weight: 700;"));

    hud_layout->addWidget(layer_combo_);
    hud_layout->addWidget(center_uav_button_);
    hud_layout->addWidget(zoom_label_);

    loadPersistedProvider();
    updateHudControls();

    connect(layer_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (idx < 0 || layer_combo_ == nullptr) {
            return;
        }
        setProvider(layer_combo_->itemData(idx).value<TileProvider>());
    });

    connect(center_uav_button_, &QPushButton::clicked, this, [this]() {
        centerOnVehicleOrDefault();
    });

    if (tile_cache_ != nullptr) {
        connect(tile_cache_, &TileCache::tileReady, this,
                [this](TileProvider ready_provider, const TileCoord& coord) {
                    if (ready_provider == provider_ && coord.z == zoom_) {
                        update();
                    }
                });
    }
}

void OfflineMapWidget::setCenter(const sar::geo::GeoPoint& center, int zoom) {
    center_ = clampCenter(center);
    zoom_ = std::clamp(zoom, TileCache::kMinZoom, TileCache::kMaxZoom);
    updateHudControls();
    update();
}

void OfflineMapWidget::setCenter(const sar::geo::GeoPoint& center) {
    setCenter(center, zoom_);
}

sar::geo::GeoPoint OfflineMapWidget::center() const noexcept {
    return center_;
}

int OfflineMapWidget::zoom() const noexcept {
    return zoom_;
}

void OfflineMapWidget::setProvider(TileProvider provider) {
    if (provider_ == provider) {
        return;
    }
    provider_ = provider;

    if (layer_combo_ != nullptr) {
        const QSignalBlocker blocker(layer_combo_);
        for (int i = 0; i < layer_combo_->count(); ++i) {
            if (layer_combo_->itemData(i).value<TileProvider>() == provider_) {
                layer_combo_->setCurrentIndex(i);
                break;
            }
        }
    }

    savePersistedProvider();
    emit providerChanged(provider_);
    update();
}

TileProvider OfflineMapWidget::provider() const noexcept {
    return provider_;
}

void OfflineMapWidget::setPersistSettings(bool enabled) {
    persist_settings_ = enabled;
}

void OfflineMapWidget::updateVehicle(const VehicleState& state) {
    vehicle_state_ = state;
    has_vehicle_update_ = true;

    if (isValidCoordinate(state.position)) {
        const bool should_append =
            trail_.empty() ||
            std::abs(trail_.back().lat_deg - state.position.lat_deg) > 1e-7 ||
            std::abs(trail_.back().lon_deg - state.position.lon_deg) > 1e-7;
        if (should_append) {
            if (trail_.size() >= kMaxTrailPoints) {
                trail_.pop_front();
            }
            trail_.push_back(state.position);
        }
    }
    update();
}

void OfflineMapWidget::clearTrail() {
    trail_.clear();
    update();
}

void OfflineMapWidget::setMissionItems(const QList<MissionItem>& items) {
    mission_items_ = items;
    update();
}

void OfflineMapWidget::setGeofence(const sar::geo::GeoPoint& home, const GeofenceConfig& config) {
    geofence_home_ = home;
    geofence_ = config;
    update();
}

void OfflineMapWidget::setWaypointEditMode(bool enabled) {
    waypoint_edit_mode_ = enabled;
    if (!is_panning_) {
        setCursor(waypoint_edit_mode_ ? Qt::CrossCursor : Qt::OpenHandCursor);
    }
    update();
}

bool OfflineMapWidget::waypointEditMode() const noexcept {
    return waypoint_edit_mode_;
}

void OfflineMapWidget::addOverlay(IMapOverlay* overlay) {
    if (overlay != nullptr && !overlays_.contains(overlay)) {
        overlays_.append(overlay);
        update();
    }
}

void OfflineMapWidget::removeOverlay(IMapOverlay* overlay) {
    if (overlays_.removeAll(overlay) > 0) {
        update();
    }
}

MapProjection OfflineMapWidget::currentProjection() const {
    const sar::geo::GeoPoint c = center_;
    const int z = zoom_;
    const double half_w = static_cast<double>(width()) * 0.5;
    const double half_h = static_cast<double>(height()) * 0.5;
    const QPointF world_center = TileCache::latLonToWorldPixel(c.lat_deg, c.lon_deg, z);

    MapProjection proj;
    proj.zoom = z;
    proj.geoToScreen = [world_center, z, half_w, half_h](const sar::geo::GeoPoint& pt) {
        const QPointF world_pt = TileCache::latLonToWorldPixel(pt.lat_deg, pt.lon_deg, z);
        return QPointF(world_pt.x() - world_center.x() + half_w,
                       world_pt.y() - world_center.y() + half_h);
    };
    proj.screenToGeo = [world_center, z, half_w, half_h](const QPointF& pos) {
        return TileCache::worldPixelToLatLon(world_center.x() + (pos.x() - half_w),
                                             world_center.y() + (pos.y() - half_h),
                                             z);
    };
    return proj;
}

MapBounds OfflineMapWidget::visibleBounds() const {
    const MapProjection proj = currentProjection();
    const double w = static_cast<double>(std::max(1, width()));
    const double h = static_cast<double>(std::max(1, height()));
    const sar::geo::GeoPoint top_left = proj.screenToGeo(QPointF(0.0, 0.0));
    const sar::geo::GeoPoint bottom_right = proj.screenToGeo(QPointF(w, h));
    return MapBounds{
        std::min(top_left.lat_deg, bottom_right.lat_deg),
        std::min(top_left.lon_deg, bottom_right.lon_deg),
        std::max(top_left.lat_deg, bottom_right.lat_deg),
        std::max(top_left.lon_deg, bottom_right.lon_deg),
    };
}

QSize OfflineMapWidget::minimumSizeHint() const {
    return QSize(360, 260);
}

QSize OfflineMapWidget::sizeHint() const {
    return QSize(720, 540);
}

void OfflineMapWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    painter.fillRect(rect(), QColor(QString::fromLatin1(kBgCanvas)));

    const QPointF world_center =
        TileCache::latLonToWorldPixel(center_.lat_deg, center_.lon_deg, zoom_);
    const MapProjection proj = currentProjection();

    drawTiles(painter, world_center);
    drawGeofence(painter, proj);
    drawTrail(painter, proj);
    drawMission(painter, proj);

    const QList<IMapOverlay*> overlay_snapshot = overlays_;
    for (IMapOverlay* overlay : overlay_snapshot) {
        if (overlay != nullptr) {
            painter.save();
            overlay->paint(painter, proj);
            painter.restore();
        }
    }

    drawVehicleIcon(painter, proj);
    drawScaleBar(painter);
}

void OfflineMapWidget::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    updateHudControls();
}

void OfflineMapWidget::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        left_pressed_ = true;
        is_panning_ = false;
        press_pos_ = event->position();
        last_pan_pos_ = event->position();
        event->accept();
        return;
    }
    QWidget::mousePressEvent(event);
}

void OfflineMapWidget::mouseMoveEvent(QMouseEvent* event) {
    if (left_pressed_ && (event->buttons() & Qt::LeftButton)) {
        if (!is_panning_) {
            const QPointF total_delta = event->position() - press_pos_;
            if (std::hypot(total_delta.x(), total_delta.y()) > kPanThresholdPx) {
                is_panning_ = true;
                setCursor(Qt::ClosedHandCursor);
            }
        }

        if (is_panning_) {
            const QPointF step = event->position() - last_pan_pos_;
            last_pan_pos_ = event->position();

            QPointF world_center =
                TileCache::latLonToWorldPixel(center_.lat_deg, center_.lon_deg, zoom_);
            world_center -= step;
            center_ = clampCenter(
                TileCache::worldPixelToLatLon(world_center.x(), world_center.y(), zoom_));
            update();
        }
        event->accept();
        return;
    }
    QWidget::mouseMoveEvent(event);
}

void OfflineMapWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && left_pressed_) {
        const bool was_panning = is_panning_;
        left_pressed_ = false;
        is_panning_ = false;
        setCursor(waypoint_edit_mode_ ? Qt::CrossCursor : Qt::OpenHandCursor);

        if (!was_panning) {
            const QPointF pos = event->position();
            const sar::geo::GeoPoint geo = currentProjection().screenToGeo(pos);
            const QList<IMapOverlay*> overlay_snapshot = overlays_;
            for (auto it = overlay_snapshot.rbegin(); it != overlay_snapshot.rend(); ++it) {
                if (*it != nullptr && (*it)->handleClick(pos, geo)) {
                    event->accept();
                    return;
                }
            }
            if (waypoint_edit_mode_) {
                emit waypointClicked(geo.lat_deg, geo.lon_deg);
            }
        }
        event->accept();
        return;
    }
    QWidget::mouseReleaseEvent(event);
}

void OfflineMapWidget::wheelEvent(QWheelEvent* event) {
    int delta_y = event->angleDelta().y();
    if (delta_y == 0) {
        delta_y = event->pixelDelta().y();
    }
    if (delta_y == 0) {
        event->ignore();
        return;
    }

    const int step = (delta_y > 0) ? 1 : -1;
    const int new_zoom = std::clamp(zoom_ + step, TileCache::kMinZoom, TileCache::kMaxZoom);
    if (new_zoom == zoom_) {
        event->accept();
        return;
    }

    const QPointF cursor_pos = event->position();
    const sar::geo::GeoPoint anchor_geo = currentProjection().screenToGeo(cursor_pos);
    const QPointF anchor_world_new =
        TileCache::latLonToWorldPixel(anchor_geo.lat_deg, anchor_geo.lon_deg, new_zoom);

    const QPointF half_viewport(static_cast<double>(width()) * 0.5,
                                static_cast<double>(height()) * 0.5);
    const QPointF new_world_center = anchor_world_new - (cursor_pos - half_viewport);

    zoom_ = new_zoom;
    center_ = clampCenter(
        TileCache::worldPixelToLatLon(new_world_center.x(), new_world_center.y(), zoom_));
    updateHudControls();
    update();
    event->accept();
}

void OfflineMapWidget::contextMenuEvent(QContextMenuEvent* event) {
    const sar::geo::GeoPoint geo = currentProjection().screenToGeo(QPointF(event->pos()));
    QMenu menu(this);
    QAction* guided_action = menu.addAction(QStringLiteral("Buraya Git (GUIDED)"));
    connect(guided_action, &QAction::triggered, this, [this, geo]() {
        emit guidedTargetRequested(geo.lat_deg, geo.lon_deg);
    });
    menu.exec(event->globalPos());
}

bool OfflineMapWidget::canPersistSettings() const {
    return persist_settings_ &&
           !QCoreApplication::organizationName().isEmpty() &&
           !QCoreApplication::applicationName().isEmpty();
}

void OfflineMapWidget::loadPersistedProvider() {
    if (!canPersistSettings()) {
        return;
    }
    QSettings settings;
    const QString key = settings.value(QString::fromLatin1(kSettingsProviderKey)).toString();
    TileProvider loaded{};
    if (parseProviderKey(key, loaded)) {
        provider_ = loaded;
        if (layer_combo_ != nullptr) {
            const QSignalBlocker blocker(layer_combo_);
            for (int i = 0; i < layer_combo_->count(); ++i) {
                if (layer_combo_->itemData(i).value<TileProvider>() == provider_) {
                    layer_combo_->setCurrentIndex(i);
                    break;
                }
            }
        }
    }
}

void OfflineMapWidget::savePersistedProvider() const {
    if (!canPersistSettings()) {
        return;
    }
    QSettings settings;
    settings.setValue(QString::fromLatin1(kSettingsProviderKey), TileCache::providerKey(provider_));
}

void OfflineMapWidget::updateHudControls() {
    if (zoom_label_ != nullptr) {
        zoom_label_->setText(QStringLiteral("Z%1").arg(zoom_));
    }
    if (hud_panel_ != nullptr) {
        hud_panel_->adjustSize();
        hud_panel_->move(10, 10);
        hud_panel_->raise();
    }
}

void OfflineMapWidget::centerOnVehicleOrDefault() {
    if (has_vehicle_update_ && isValidCoordinate(vehicle_state_.position)) {
        setCenter(vehicle_state_.position);
    } else {
        setCenter(sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon});
    }
}

void OfflineMapWidget::drawTiles(QPainter& painter, const QPointF& world_center) {
    const double half_w = static_cast<double>(width()) * 0.5;
    const double half_h = static_cast<double>(height()) * 0.5;
    const double world_left = world_center.x() - half_w;
    const double world_top = world_center.y() - half_h;
    const double world_right = world_center.x() + half_w;
    const double world_bottom = world_center.y() + half_h;

    const int max_tile = (1 << zoom_) - 1;
    const int tx_start = std::clamp(
        static_cast<int>(std::floor(world_left / TileCache::kTileSizePx)), 0, max_tile);
    const int tx_end = std::clamp(
        static_cast<int>(std::floor(world_right / TileCache::kTileSizePx)), 0, max_tile);
    const int ty_start = std::clamp(
        static_cast<int>(std::floor(world_top / TileCache::kTileSizePx)), 0, max_tile);
    const int ty_end = std::clamp(
        static_cast<int>(std::floor(world_bottom / TileCache::kTileSizePx)), 0, max_tile);

    const bool strict_offline = (tile_cache_ == nullptr) || tile_cache_->isStrictOffline();
    const QString missing_label =
        strict_offline ? QStringLiteral("Önbellekte yok") : QStringLiteral("Yükleniyor...");
    const QColor canvas_bg(QString::fromLatin1(kBgCanvas));
    const QColor grid_border(QString::fromLatin1(kBorder));
    const QColor muted_text(QString::fromLatin1(kTextMuted));

    painter.save();
    QFont placeholder_font = painter.font();
    placeholder_font.setPixelSize(11);

    for (int ty = ty_start; ty <= ty_end; ++ty) {
        for (int tx = tx_start; tx <= tx_end; ++tx) {
            const double sx = static_cast<double>(tx) * TileCache::kTileSizePx - world_center.x() + half_w;
            const double sy = static_cast<double>(ty) * TileCache::kTileSizePx - world_center.y() + half_h;
            const QRectF tile_rect(sx, sy, TileCache::kTileSizePx, TileCache::kTileSizePx);

            std::optional<QPixmap> tile;
            if (tile_cache_ != nullptr) {
                tile = tile_cache_->getTile(provider_, TileCoord{zoom_, tx, ty});
            }

            if (tile.has_value() && !tile->isNull()) {
                painter.drawPixmap(tile_rect, *tile, QRectF(tile->rect()));
            } else {
                painter.fillRect(tile_rect, canvas_bg);
                painter.setPen(QPen(grid_border, 1.0));
                painter.setBrush(Qt::NoBrush);
                painter.drawRect(tile_rect);

                painter.setFont(placeholder_font);
                painter.setPen(muted_text);
                painter.drawText(tile_rect, Qt::AlignCenter, missing_label);
            }
        }
    }
    painter.restore();
}

void OfflineMapWidget::drawGeofence(QPainter& painter, const MapProjection& proj) const {
    if (!geofence_.enabled || geofence_.max_radius_m <= 0.0 || !isValidCoordinate(geofence_home_)) {
        return;
    }

    const QPointF home_px = proj.geoToScreen(geofence_home_);
    const double m_per_px = metersPerPixelAtLat(geofence_home_.lat_deg, zoom_);
    const double radius_px = geofence_.max_radius_m / std::max(1e-6, m_per_px);

    painter.save();
    if (radius_px >= 2.0 && radius_px <= 500000.0) {
        QPen fence_pen(QColor(QStringLiteral("#E0E0E0")), 2.0, Qt::DashLine);
        painter.setPen(fence_pen);
        painter.setBrush(QColor(255, 255, 255, 18));
        painter.drawEllipse(home_px, radius_px, radius_px);
    }

    // Home "H" badge
    const QRectF home_badge(home_px.x() - 10.0, home_px.y() - 10.0, 20.0, 20.0);
    painter.setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 1.8));
    painter.setBrush(QColor(QStringLiteral("#141414")));
    painter.drawEllipse(home_badge);

    QFont font = painter.font();
    font.setPixelSize(11);
    font.setBold(true);
    painter.setFont(font);
    painter.setPen(QColor(QStringLiteral("#FFFFFF")));
    painter.drawText(home_badge, Qt::AlignCenter, QStringLiteral("H"));
    painter.restore();
}

void OfflineMapWidget::drawTrail(QPainter& painter, const MapProjection& proj) const {
    if (trail_.size() < 2) {
        return;
    }

    QPainterPath path;
    bool started = false;
    for (const sar::geo::GeoPoint& pt : trail_) {
        const QPointF screen_pt = proj.geoToScreen(pt);
        if (!started) {
            path.moveTo(screen_pt);
            started = true;
        } else {
            path.lineTo(screen_pt);
        }
    }

    painter.save();
    QPen casing_pen(QColor(QStringLiteral("#0E0E0E")), 3.4);
    casing_pen.setCapStyle(Qt::RoundCap);
    casing_pen.setJoinStyle(Qt::RoundJoin);
    painter.setPen(casing_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(path);

    QPen trail_pen(QColor(QStringLiteral("#FFFFFF")), 2.0);
    trail_pen.setCapStyle(Qt::RoundCap);
    trail_pen.setJoinStyle(Qt::RoundJoin);
    painter.setPen(trail_pen);
    painter.drawPath(path);
    painter.restore();
}

void OfflineMapWidget::drawMission(QPainter& painter, const MapProjection& proj) const {
    QList<QPointF> wp_points;
    wp_points.reserve(mission_items_.size());
    for (const MissionItem& item : mission_items_) {
        const sar::geo::GeoPoint pt{item.lat, item.lon};
        if (isValidCoordinate(pt)) {
            wp_points.append(proj.geoToScreen(pt));
        }
    }

    if (wp_points.isEmpty()) {
        return;
    }

    painter.save();
    if (wp_points.size() >= 2) {
        QPainterPath path;
        path.moveTo(wp_points.first());
        for (qsizetype i = 1; i < wp_points.size(); ++i) {
            path.lineTo(wp_points.at(i));
        }
        QPen casing_pen(QColor(QStringLiteral("#0E0E0E")), 3.6);
        casing_pen.setCapStyle(Qt::RoundCap);
        casing_pen.setJoinStyle(Qt::RoundJoin);
        painter.setPen(casing_pen);
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(path);

        QPen line_pen(QColor(QStringLiteral("#D9D9D9")), 2.0);
        line_pen.setCapStyle(Qt::RoundCap);
        line_pen.setJoinStyle(Qt::RoundJoin);
        painter.setPen(line_pen);
        painter.drawPath(path);
    }

    QFont wp_font = painter.font();
    wp_font.setPixelSize(10);
    wp_font.setBold(true);
    painter.setFont(wp_font);

    for (qsizetype i = 0; i < wp_points.size(); ++i) {
        const QPointF& p = wp_points.at(i);
        const QRectF circle(p.x() - 10.0, p.y() - 10.0, 20.0, 20.0);
        painter.setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 1.8));
        painter.setBrush(QColor(QStringLiteral("#141414")));
        painter.drawEllipse(circle);

        painter.setPen(QColor(QStringLiteral("#FFFFFF")));
        painter.drawText(circle, Qt::AlignCenter, QString::number(i + 1));
    }
    painter.restore();
}

void OfflineMapWidget::drawVehicleIcon(QPainter& painter, const MapProjection& proj) const {
    if (!isValidCoordinate(vehicle_state_.position)) {
        return;
    }

    const QPointF uav_pos = proj.geoToScreen(vehicle_state_.position);
    const double yaw_deg = std::isfinite(vehicle_state_.yaw_deg) ? vehicle_state_.yaw_deg : 0.0;

    painter.save();
    painter.translate(uav_pos);
    painter.rotate(yaw_deg);

    QPolygonF delta;
    delta << QPointF(0.0, -14.0)
          << QPointF(10.0, 11.0)
          << QPointF(0.0, 5.0)
          << QPointF(-10.0, 11.0);

    painter.setPen(QPen(QColor(QStringLiteral("#0E0E0E")), 2.2, Qt::SolidLine,
                        Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(QColor(QStringLiteral("#FFFFFF")));
    painter.drawPolygon(delta);

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(vehicle_state_.armed ? QString::fromLatin1(kBadgeRed)
                                                 : QStringLiteral("#525252")));
    painter.drawEllipse(QPointF(0.0, -1.0), 2.8, 2.8);
    painter.restore();
}

void OfflineMapWidget::drawScaleBar(QPainter& painter) const {
    static constexpr std::array<int, 12> kStepsMeters{
        10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000};

    const double m_per_px = std::max(1e-6, metersPerPixelAtLat(center_.lat_deg, zoom_));
    int chosen_m = kStepsMeters.front();
    for (int step_m : kStepsMeters) {
        if (static_cast<double>(step_m) / m_per_px <= 130.0) {
            chosen_m = step_m;
        }
    }

    const double raw_px = static_cast<double>(chosen_m) / m_per_px;
    const double bar_px = std::clamp(raw_px, 18.0, 136.0);
    const QString label = (chosen_m >= 1000)
                              ? QStringLiteral("%1 km").arg(chosen_m / 1000)
                              : QStringLiteral("%1 m").arg(chosen_m);

    const double pill_w = std::max(bar_px + 20.0, 68.0);
    const double pill_h = 28.0;
    const double margin = 12.0;
    const QRectF pill(margin, static_cast<double>(height()) - pill_h - margin, pill_w, pill_h);

    painter.save();
    painter.setPen(QPen(QColor(QStringLiteral("#3A3A3A")), 1.0));
    painter.setBrush(QColor(14, 14, 14, 225));
    painter.drawRoundedRect(pill, 2.0, 2.0);

    QFont font = painter.font();
    font.setPixelSize(10);
    font.setBold(true);
    painter.setFont(font);
    painter.setPen(QColor(QString::fromLatin1(kTextPrimary)));
    painter.drawText(QRectF(pill.left(), pill.top() + 2.0, pill.width(), 13.0),
                     Qt::AlignCenter, label);

    const double x_start = pill.center().x() - bar_px * 0.5;
    const double x_end = pill.center().x() + bar_px * 0.5;
    const double y_bar = pill.bottom() - 7.0;

    painter.setPen(QPen(QColor(QString::fromLatin1(kTextPrimary)), 1.8));
    painter.drawLine(QPointF(x_start, y_bar), QPointF(x_end, y_bar));
    painter.drawLine(QPointF(x_start, y_bar - 4.0), QPointF(x_start, y_bar));
    painter.drawLine(QPointF(x_end, y_bar - 4.0), QPointF(x_end, y_bar));
    painter.restore();
}

} // namespace sar::gcs
