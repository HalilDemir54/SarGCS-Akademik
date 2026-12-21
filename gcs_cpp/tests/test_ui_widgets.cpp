#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <QAbstractSocket>
#include <QApplication>
#include <QBuffer>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QHash>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSettings>
#include <QSignalSpy>
#include <QSpinBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTest>
#include <QWheelEvent>

#include "core/comms/transport.hpp"
#include "core/map/tile_cache.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/mission_manager.hpp"
#include "core/mavlink/parameter_manager.hpp"
#include "core/mavlink/vehicle_state.hpp"
#include "core/sar/sar_bridge_server.hpp"
#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "core/storage/session_database.hpp"
#include "sar_protocol/framing.hpp"
#include "sar_protocol/messages.hpp"
#include "sar_protocol/types.hpp"
#include "ui/detection_pin_overlay.hpp"
#include "ui/main_window.hpp"
#include "ui/mavlink_console_widget.hpp"
#include "ui/mission_panel.hpp"
#include "ui/offline_map_widget.hpp"
#include "ui/parameter_panel.hpp"
#include "ui/pfd_hud_widget.hpp"
#include "ui/pin_popup_dialog.hpp"
#include "ui/sar_panel.hpp"
#include "ui/telemetry_panel.hpp"
#include "ui/theme.hpp"
#include "ui/tile_prefetch_dialog.hpp"
#include "vlm/vlm_supervisor.hpp"

namespace {

using sar::gcs::ArduCopterMode;
using sar::gcs::GeofenceConfig;
using sar::gcs::GpsFixType;
using sar::gcs::IMapOverlay;
using sar::gcs::LinkState;
using sar::gcs::MapProjection;
using sar::gcs::MissionItem;
using sar::gcs::OfflineMapWidget;
using sar::gcs::PfdHudWidget;
using sar::gcs::TelemetryPanel;
using sar::gcs::TileCache;
using sar::gcs::TileCoord;
using sar::gcs::TilePrefetchDialog;
using sar::gcs::TileProvider;
using sar::gcs::VehicleState;
using sar::gcs::applyCockpitTheme;

QByteArray makeMapTestPngBytes() {
    QImage img(16, 16, QImage::Format_RGB32);
    img.fill(QColor(QStringLiteral("#2D5A27")));
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    return bytes;
}

class FakeMapOverlay final : public IMapOverlay {
public:
    explicit FakeMapOverlay(QPointF intercept_center, double intercept_radius_px = 24.0)
        : intercept_center_(intercept_center)
        , intercept_radius_px_(intercept_radius_px) {}

    void paint(QPainter& painter, const MapProjection& proj) override {
        ++paint_count;
        last_zoom = proj.zoom;
        if (proj.geoToScreen) {
            last_projected_home = proj.geoToScreen(
                sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon});
        }
        painter.save();
        painter.setPen(QPen(Qt::yellow, 2.0));
        painter.drawEllipse(intercept_center_, 8.0, 8.0);
        painter.restore();
    }

    bool handleClick(const QPointF& screen_pos, const sar::geo::GeoPoint& geo_pos) override {
        ++click_call_count;
        last_click_screen = screen_pos;
        last_click_geo = geo_pos;
        const double dist = std::hypot(screen_pos.x() - intercept_center_.x(),
                                       screen_pos.y() - intercept_center_.y());
        return dist <= intercept_radius_px_;
    }

    int paint_count{0};
    int click_call_count{0};
    int last_zoom{0};
    QPointF last_projected_home{};
    QPointF last_click_screen{};
    sar::geo::GeoPoint last_click_geo{};

private:
    QPointF intercept_center_;
    double intercept_radius_px_;
};

class HoldingLoopbackTileServer final : public QObject {
public:
    explicit HoldingLoopbackTileServer(QObject* parent = nullptr)
        : QObject(parent) {
        connect(&server_, &QTcpServer::newConnection, this, [this]() {
            while (QTcpSocket* sock = server_.nextPendingConnection()) {
                buffers_.insert(sock, QByteArray{});
                connect(sock, &QTcpSocket::readyRead, this, [this, sock]() {
                    buffers_[sock].append(sock->readAll());
                    if (buffers_[sock].contains("\r\n\r\n") && !held_sockets_.contains(sock)) {
                        held_sockets_.append(sock);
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

    ~HoldingLoopbackTileServer() override {
        const QList<QTcpSocket*> sockets = held_sockets_;
        for (QTcpSocket* sock : sockets) {
            if (sock != nullptr) {
                sock->abort();
            }
        }
        server_.close();
    }

    [[nodiscard]] bool start() {
        return server_.listen(QHostAddress::LocalHost, 0);
    }

    [[nodiscard]] quint16 port() const noexcept {
        return server_.serverPort();
    }

    [[nodiscard]] int heldCount() const noexcept {
        return static_cast<int>(held_sockets_.size());
    }

private:
    QTcpServer server_;
    QHash<QTcpSocket*, QByteArray> buffers_;
    QList<QTcpSocket*> held_sockets_;
};

QStringList collectLabelTexts(const QWidget& root) {
    QStringList texts;
    const auto labels = root.findChildren<QLabel*>();
    for (const QLabel* label : labels) {
        if (label != nullptr) {
            texts.append(label->text());
        }
    }
    return texts;
}

TEST(ThemeTest, AppliesCockpitDarkPaletteAndStylesheet) {
    ASSERT_NE(qApp, nullptr);
    applyCockpitTheme(*qApp);

    const QColor canvas(QString::fromLatin1(sar::gcs::kBgCanvas));
    const QColor panel(QString::fromLatin1(sar::gcs::kBgPanel));
    const QColor border(QString::fromLatin1(sar::gcs::kBorder));
    // Industrial Avionics Dark Steel hierarchy: canvas < panel < border
    EXPECT_LT(canvas.lightness(), panel.lightness());
    EXPECT_LT(panel.lightness(), border.lightness());
    EXPECT_LT(canvas.lightness(), 60);
    EXPECT_LE(std::max({canvas.red(), canvas.green(), canvas.blue()}) -
                  std::min({canvas.red(), canvas.green(), canvas.blue()}),
              16);

    const QString sheet = qApp->styleSheet();
    EXPECT_FALSE(sheet.isEmpty());
    EXPECT_TRUE(sheet.contains(QString::fromLatin1(sar::gcs::kBgCanvas), Qt::CaseInsensitive));
    EXPECT_TRUE(sheet.contains(QString::fromLatin1(sar::gcs::kBgPanel), Qt::CaseInsensitive));
    EXPECT_FALSE(sheet.contains(QStringLiteral("#0F1419"), Qt::CaseInsensitive));
    EXPECT_FALSE(sheet.contains(QStringLiteral("#388BFD"), Qt::CaseInsensitive));
    EXPECT_EQ(qApp->palette().color(QPalette::Window).name().toUpper(),
              QString::fromLatin1(sar::gcs::kBgCanvas).toUpper());
}

TEST(PfdHudWidgetTest, RendersLevelArmedAndLinkLostStates) {
    PfdHudWidget hud;
    hud.resize(360, 260);
    EXPECT_GE(hud.minimumSizeHint().width(), 220);
    EXPECT_GE(hud.sizeHint().height(), 200);

    // 1. Disconnected / level state
    VehicleState level_state{};
    level_state.link_state = LinkState::Disconnected;
    hud.setLinkState(LinkState::Disconnected);
    hud.setVehicleState(level_state);
    const QImage img_disconnected = hud.grab().toImage();
    ASSERT_FALSE(img_disconnected.isNull());
    EXPECT_EQ(img_disconnected.size(), QSize(360, 260));

    // 2. Connected + ARMED + roll=22.5 + pitch=-10 + RTL
    VehicleState armed_state{};
    armed_state.link_state = LinkState::Connected;
    armed_state.armed = true;
    armed_state.roll_deg = 22.5;
    armed_state.pitch_deg = -10.0;
    armed_state.yaw_deg = 135.0;
    armed_state.groundspeed_mps = 8.4;
    armed_state.rel_alt_m = 42.5;
    armed_state.climbrate_mps = 1.6;
    armed_state.battery_pct = 78;
    armed_state.battery_v = 15.8;
    armed_state.custom_mode = static_cast<std::uint32_t>(ArduCopterMode::Rtl);
    armed_state.flight_mode = ArduCopterMode::Rtl;

    hud.setLinkState(LinkState::Connected);
    hud.setVehicleState(armed_state);
    const QImage img_armed = hud.grab().toImage();
    ASSERT_FALSE(img_armed.isNull());
    EXPECT_NE(img_disconnected, img_armed);

    // 3. LinkLost banner state
    hud.setLinkState(LinkState::LinkLost);
    const QImage img_link_lost = hud.grab().toImage();
    ASSERT_FALSE(img_link_lost.isNull());
    EXPECT_NE(img_armed, img_link_lost);

    // 4. NaN / Inf resilience
    VehicleState nan_state = armed_state;
    nan_state.roll_deg = std::numeric_limits<double>::quiet_NaN();
    nan_state.pitch_deg = std::numeric_limits<double>::infinity();
    nan_state.yaw_deg = -std::numeric_limits<double>::infinity();
    nan_state.groundspeed_mps = std::numeric_limits<double>::quiet_NaN();
    nan_state.rel_alt_m = std::numeric_limits<double>::quiet_NaN();
    nan_state.climbrate_mps = std::numeric_limits<double>::quiet_NaN();
    nan_state.battery_v = std::numeric_limits<double>::quiet_NaN();

    hud.setLinkState(LinkState::Connecting);
    hud.setVehicleState(nan_state);
    const QImage img_nan = hud.grab().toImage();
    ASSERT_FALSE(img_nan.isNull());
}

TEST(TelemetryPanelTest, GuardsCriticalCommandsWithConfirmation) {
    TelemetryPanel panel;

    const QString initial_joined = collectLabelTexts(panel).join(QStringLiteral(" | "));
    EXPECT_TRUE(initial_joined.contains(QStringLiteral("BEKLENİYOR / BAĞLI DEĞİL")));
    EXPECT_TRUE(initial_joined.contains(QStringLiteral("DISARMED")));

    auto* arm_btn = panel.findChild<QPushButton*>(QStringLiteral("armButton"));
    auto* disarm_btn = panel.findChild<QPushButton*>(QStringLiteral("disarmButton"));
    auto* force_arm_btn = panel.findChild<QPushButton*>(QStringLiteral("forceArmButton"));
    auto* rtl_btn = panel.findChild<QPushButton*>(QStringLiteral("rtlButton"));
    auto* land_btn = panel.findChild<QPushButton*>(QStringLiteral("landButton"));
    auto* mode_combo = panel.findChild<QComboBox*>(QStringLiteral("modeCombo"));
    auto* apply_mode_btn = panel.findChild<QPushButton*>(QStringLiteral("applyModeButton"));
    auto* set_home_btn = panel.findChild<QPushButton*>(QStringLiteral("setHomeButton"));

    ASSERT_NE(arm_btn, nullptr);
    ASSERT_NE(disarm_btn, nullptr);
    ASSERT_NE(force_arm_btn, nullptr);
    ASSERT_NE(rtl_btn, nullptr);
    ASSERT_NE(land_btn, nullptr);
    ASSERT_NE(mode_combo, nullptr);
    ASSERT_NE(apply_mode_btn, nullptr);
    ASSERT_NE(set_home_btn, nullptr);

    QSignalSpy arm_disarm_spy(&panel, &TelemetryPanel::armDisarmRequested);
    QSignalSpy rtl_spy(&panel, &TelemetryPanel::rtlRequested);
    QSignalSpy land_spy(&panel, &TelemetryPanel::landRequested);
    QSignalSpy mode_spy(&panel, &TelemetryPanel::flightModeRequested);
    QSignalSpy home_spy(&panel, &TelemetryPanel::setHomeRequested);

    std::vector<std::pair<QString, QString>> prompts;
    panel.setConfirmCallback([&](const QString& title, const QString& body) {
        prompts.emplace_back(title, body);
        return false;
    });

    arm_btn->click();
    disarm_btn->click();
    force_arm_btn->click();
    rtl_btn->click();
    land_btn->click();

    EXPECT_EQ(prompts.size(), 5U);
    for (const auto& [title, body] : prompts) {
        EXPECT_FALSE(title.trimmed().isEmpty());
        EXPECT_FALSE(body.trimmed().isEmpty());
    }
    EXPECT_EQ(arm_disarm_spy.count(), 0);
    EXPECT_EQ(rtl_spy.count(), 0);
    EXPECT_EQ(land_spy.count(), 0);

    prompts.clear();
    panel.setConfirmCallback([&](const QString& title, const QString& body) {
        prompts.emplace_back(title, body);
        return true;
    });

    arm_btn->click();
    disarm_btn->click();
    force_arm_btn->click();
    rtl_btn->click();
    land_btn->click();

    EXPECT_EQ(prompts.size(), 5U);
    ASSERT_EQ(arm_disarm_spy.count(), 3);
    EXPECT_EQ(arm_disarm_spy.at(0).at(0).toBool(), true);
    EXPECT_EQ(arm_disarm_spy.at(0).at(1).toBool(), false);
    EXPECT_EQ(arm_disarm_spy.at(1).at(0).toBool(), false);
    EXPECT_EQ(arm_disarm_spy.at(1).at(1).toBool(), false);
    EXPECT_EQ(arm_disarm_spy.at(2).at(0).toBool(), true);
    EXPECT_EQ(arm_disarm_spy.at(2).at(1).toBool(), true);
    EXPECT_EQ(rtl_spy.count(), 1);
    EXPECT_EQ(land_spy.count(), 1);

    prompts.clear();
    const int loiter_idx = mode_combo->findData(QVariant::fromValue(ArduCopterMode::Loiter));
    ASSERT_GE(loiter_idx, 0);
    mode_combo->setCurrentIndex(loiter_idx);
    apply_mode_btn->click();
    EXPECT_TRUE(prompts.empty());
    ASSERT_EQ(mode_spy.count(), 1);
    EXPECT_EQ(mode_spy.at(0).at(0).value<ArduCopterMode>(), ArduCopterMode::Loiter);

    const int rtl_idx = mode_combo->findData(QVariant::fromValue(ArduCopterMode::Rtl));
    const int land_idx = mode_combo->findData(QVariant::fromValue(ArduCopterMode::Land));
    ASSERT_GE(rtl_idx, 0);
    ASSERT_GE(land_idx, 0);

    prompts.clear();
    panel.setConfirmCallback([&](const QString& title, const QString& body) {
        prompts.emplace_back(title, body);
        return false;
    });
    mode_combo->setCurrentIndex(rtl_idx);
    apply_mode_btn->click();
    mode_combo->setCurrentIndex(land_idx);
    apply_mode_btn->click();

    EXPECT_EQ(prompts.size(), 2U);
    for (const auto& [title, body] : prompts) {
        EXPECT_FALSE(title.trimmed().isEmpty());
        EXPECT_FALSE(body.trimmed().isEmpty());
    }
    EXPECT_EQ(mode_spy.count(), 1);

    prompts.clear();
    panel.setConfirmCallback([&](const QString& title, const QString& body) {
        prompts.emplace_back(title, body);
        return true;
    });
    mode_combo->setCurrentIndex(rtl_idx);
    apply_mode_btn->click();
    mode_combo->setCurrentIndex(land_idx);
    apply_mode_btn->click();

    EXPECT_EQ(prompts.size(), 2U);
    ASSERT_EQ(mode_spy.count(), 3);
    EXPECT_EQ(mode_spy.at(1).at(0).value<ArduCopterMode>(), ArduCopterMode::Rtl);
    EXPECT_EQ(mode_spy.at(2).at(0).value<ArduCopterMode>(), ArduCopterMode::Land);

    set_home_btn->click();
    EXPECT_EQ(home_spy.count(), 1);

    VehicleState connected{};
    connected.link_state = LinkState::Connected;
    connected.armed = true;
    connected.custom_mode = static_cast<std::uint32_t>(ArduCopterMode::Guided);
    connected.flight_mode = ArduCopterMode::Guided;
    connected.gps_fix = GpsFixType::Fix3D;
    connected.satellites_visible = 12;
    connected.gps_hdop = 0.85;
    connected.rel_alt_m = 25.4;
    connected.amsl_alt_m = 148.2;
    connected.groundspeed_mps = 6.3;
    connected.airspeed_mps = 6.9;
    connected.climbrate_mps = 0.7;
    connected.battery_v = 16.2;
    connected.battery_a = 14.5;
    connected.battery_pct = 86;
    connected.packet_loss_pct = 1.2;

    panel.updateState(connected, LinkState::Connected);
    const QString connected_joined = collectLabelTexts(panel).join(QStringLiteral(" | "));
    EXPECT_TRUE(connected_joined.contains(QStringLiteral("ARMED")));
    EXPECT_TRUE(connected_joined.contains(QStringLiteral("GUIDED")));
    EXPECT_TRUE(connected_joined.contains(QStringLiteral("3D FIX (12)")));
    EXPECT_TRUE(connected_joined.contains(QStringLiteral("BAĞLI")));

    connected.rel_alt_m = std::numeric_limits<double>::quiet_NaN();
    connected.packet_loss_pct = std::numeric_limits<double>::infinity();
    panel.updateState(connected, LinkState::LinkLost);
    const QString link_lost_joined = collectLabelTexts(panel).join(QStringLiteral(" | "));
    EXPECT_TRUE(link_lost_joined.contains(QStringLiteral("BAĞLANTI KOPTU")));
    EXPECT_FALSE(link_lost_joined.contains(QStringLiteral("nan"), Qt::CaseInsensitive));
    EXPECT_FALSE(link_lost_joined.contains(QStringLiteral("inf"), Qt::CaseInsensitive));
}

TEST(OfflineMapWidgetTest, DefaultsToHomeSwitchesLayersAndStrictOffline) {
    // Ensure test harness leaves QSettings organization scope empty so registry is never touched
    EXPECT_TRUE(QCoreApplication::organizationName().isEmpty());

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("map_widget_tiles.sqlite"));

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(true);

    const TileCoord home_tile =
        TileCache::latLonToTile(TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon, 16);
    ASSERT_TRUE(cache.putTile(TileProvider::EsriSatellite, home_tile, makeMapTestPngBytes(), 100));

    OfflineMapWidget map(&cache);
    map.resize(640, 480);

    EXPECT_NEAR(map.center().lat_deg, TileCache::kDefaultHomeLat, 1e-5);
    EXPECT_NEAR(map.center().lon_deg, TileCache::kDefaultHomeLon, 1e-5);
    EXPECT_EQ(map.zoom(), 16);
    EXPECT_EQ(map.provider(), TileProvider::EsriSatellite);

    auto* hud_panel = map.findChild<QFrame*>(QStringLiteral("mapHudPanel"));
    auto* layer_combo = map.findChild<QComboBox*>(QStringLiteral("layerCombo"));
    auto* center_uav_btn = map.findChild<QPushButton*>(QStringLiteral("centerUavButton"));
    ASSERT_NE(hud_panel, nullptr);
    ASSERT_NE(layer_combo, nullptr);
    ASSERT_NE(center_uav_btn, nullptr);
    EXPECT_EQ(hud_panel->cursor().shape(), Qt::ArrowCursor);
    EXPECT_TRUE(hud_panel->testAttribute(Qt::WA_NoMousePropagation));
    ASSERT_EQ(layer_combo->count(), 3);
    EXPECT_EQ(layer_combo->itemText(0), QStringLiteral("Esri Uydu"));
    EXPECT_EQ(layer_combo->itemText(1), QStringLiteral("OpenStreetMap"));
    EXPECT_EQ(layer_combo->itemText(2), QStringLiteral("OpenTopoMap"));

    QSignalSpy provider_spy(&map, &OfflineMapWidget::providerChanged);
    const QImage img_esri = map.grab().toImage();
    ASSERT_FALSE(img_esri.isNull());
    EXPECT_EQ(img_esri.size(), QSize(640, 480));

    layer_combo->setCurrentIndex(1);
    EXPECT_EQ(map.provider(), TileProvider::OpenStreetMap);
    const QImage img_osm = map.grab().toImage();
    ASSERT_FALSE(img_osm.isNull());
    EXPECT_NE(img_esri, img_osm);

    layer_combo->setCurrentIndex(2);
    EXPECT_EQ(map.provider(), TileProvider::OpenTopoMap);
    const QImage img_topo = map.grab().toImage();
    ASSERT_FALSE(img_topo.isNull());

    ASSERT_EQ(provider_spy.count(), 2);
    EXPECT_EQ(provider_spy.at(0).at(0).value<TileProvider>(), TileProvider::OpenStreetMap);
    EXPECT_EQ(provider_spy.at(1).at(0).value<TileProvider>(), TileProvider::OpenTopoMap);
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Switch back to EsriSatellite so seeded tile renders
    map.setProvider(TileProvider::EsriSatellite);
    EXPECT_EQ(layer_combo->currentIndex(), 0);
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Register custom overlay and verify paint + click interception priority
    FakeMapOverlay overlay(QPointF(320.0, 240.0), 25.0);
    map.addOverlay(&overlay);

    // Exercise mission waypoints, geofence, and UAV trail
    QList<MissionItem> mission;
    MissionItem wp1{};
    wp1.seq = 0;
    wp1.lat = 40.905125;
    wp1.lon = 29.277744;
    wp1.alt_m = 25.0f;
    MissionItem wp2{};
    wp2.seq = 1;
    wp2.lat = 40.906000;
    wp2.lon = 29.279000;
    wp2.alt_m = 30.0f;
    mission.append(wp1);
    mission.append(wp2);
    map.setMissionItems(mission);

    GeofenceConfig fence{};
    fence.enabled = true;
    fence.max_alt_m = 100.0;
    fence.max_radius_m = 200.0;
    map.setGeofence(sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon}, fence);

    VehicleState uav{};
    uav.position = sar::geo::GeoPoint{40.905300, 29.278100};
    uav.yaw_deg = 45.0;
    map.updateVehicle(uav);
    uav.position = sar::geo::GeoPoint{40.905600, 29.278500};
    uav.yaw_deg = 90.0;
    map.updateVehicle(uav);

    const QImage img_with_layers = map.grab().toImage();
    ASSERT_FALSE(img_with_layers.isNull());
    EXPECT_GE(overlay.paint_count, 1);
    EXPECT_EQ(overlay.last_zoom, 16);
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Overlay intercepts click before waypointClicked
    map.setWaypointEditMode(true);
    EXPECT_TRUE(map.waypointEditMode());
    QSignalSpy wp_spy(&map, &OfflineMapWidget::waypointClicked);

    QTest::mouseClick(&map, Qt::LeftButton, Qt::NoModifier, QPoint(320, 240));
    EXPECT_EQ(overlay.click_call_count, 1);
    EXPECT_EQ(wp_spy.count(), 0);

    // Clicking away from overlay emits waypointClicked
    QTest::mouseClick(&map, Qt::LeftButton, Qt::NoModifier, QPoint(450, 320));
    EXPECT_EQ(overlay.click_call_count, 2);
    ASSERT_EQ(wp_spy.count(), 1);
    const sar::geo::GeoPoint expected_geo = map.currentProjection().screenToGeo(QPointF(450.0, 320.0));
    EXPECT_NEAR(wp_spy.at(0).at(0).toDouble(), expected_geo.lat_deg, 1e-6);
    EXPECT_NEAR(wp_spy.at(0).at(1).toDouble(), expected_geo.lon_deg, 1e-6);

    // Center UAV button centers on latest valid UAV position
    map.setCenter(sar::geo::GeoPoint{41.0, 29.0});
    center_uav_btn->click();
    EXPECT_NEAR(map.center().lat_deg, 40.905600, 1e-5);
    EXPECT_NEAR(map.center().lon_deg, 29.278500, 1e-5);

    // Cursor-anchored wheel zoom + clamping [kMinZoom, kMaxZoom]
    const QPointF anchor_px(420.0, 310.0);
    const sar::geo::GeoPoint anchor_geo_before = map.currentProjection().screenToGeo(anchor_px);
    QWheelEvent zoom_in(anchor_px,
                        map.mapToGlobal(anchor_px),
                        QPoint(0, 0),
                        QPoint(0, 120),
                        Qt::NoButton,
                        Qt::NoModifier,
                        Qt::NoScrollPhase,
                        false);
    QApplication::sendEvent(&map, &zoom_in);
    EXPECT_EQ(map.zoom(), 17);
    const sar::geo::GeoPoint anchor_geo_after = map.currentProjection().screenToGeo(anchor_px);
    EXPECT_NEAR(anchor_geo_after.lat_deg, anchor_geo_before.lat_deg, 1e-5);
    EXPECT_NEAR(anchor_geo_after.lon_deg, anchor_geo_before.lon_deg, 1e-5);

    for (int i = 0; i < 10; ++i) {
        QWheelEvent up(anchor_px, map.mapToGlobal(anchor_px), QPoint(0, 0), QPoint(0, 120),
                       Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(&map, &up);
    }
    EXPECT_EQ(map.zoom(), TileCache::kMaxZoom);

    for (int i = 0; i < 30; ++i) {
        QWheelEvent down(anchor_px, map.mapToGlobal(anchor_px), QPoint(0, 0), QPoint(0, -120),
                         Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(&map, &down);
    }
    EXPECT_EQ(map.zoom(), TileCache::kMinZoom);
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Reverse overlay click order: top-most overlay stops propagation before lower overlay
    FakeMapOverlay top_overlay(QPointF(320.0, 240.0), 25.0);
    map.addOverlay(&top_overlay);
    const int before_bottom_clicks = overlay.click_call_count;
    QTest::mouseClick(&map, Qt::LeftButton, Qt::NoModifier, QPoint(320, 240));
    EXPECT_EQ(top_overlay.click_call_count, 1);
    EXPECT_EQ(overlay.click_call_count, before_bottom_clicks);
    map.removeOverlay(&top_overlay);

    // Drag pan (> 4 px) updates center and does not emit waypointClicked
    map.setCenter(sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon}, 16);
    const sar::geo::GeoPoint before_pan_center = map.center();
    QSignalSpy pan_wp_spy(&map, &OfflineMapWidget::waypointClicked);
    QTest::mousePress(&map, Qt::LeftButton, Qt::NoModifier, QPoint(300, 300));
    QTest::mouseMove(&map, QPoint(350, 320));
    QTest::mouseRelease(&map, Qt::LeftButton, Qt::NoModifier, QPoint(350, 320));
    EXPECT_EQ(pan_wp_spy.count(), 0);
    EXPECT_GT(std::abs(map.center().lon_deg - before_pan_center.lon_deg), 1e-5);

    const auto bounds = map.visibleBounds();
    EXPECT_LT(bounds.min_lat, bounds.max_lat);
    EXPECT_LT(bounds.min_lon, bounds.max_lon);

    map.removeOverlay(&overlay);
    map.clearTrail();
    cache.close();
}

TEST(TilePrefetchDialogTest, ComputesTileEstimateAndRespectsStrictOffline) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("prefetch_dialog_tiles.sqlite"));

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(true);

    TilePrefetchDialog dialog(&cache,
                              TileProvider::EsriSatellite,
                              40.900,
                              29.270,
                              40.910,
                              29.285,
                              16);
    dialog.show();

    const QList<TileCoord> planned = dialog.plannedTiles();
    EXPECT_FALSE(planned.isEmpty());

    auto* start_btn = dialog.findChild<QPushButton*>(QStringLiteral("startPrefetchButton"));
    auto* banner = dialog.findChild<QLabel*>(QStringLiteral("strictOfflineBanner"));
    ASSERT_NE(start_btn, nullptr);
    ASSERT_NE(banner, nullptr);

    EXPECT_FALSE(start_btn->isEnabled());
    EXPECT_TRUE(banner->isVisible());
    EXPECT_TRUE(banner->text().contains(QStringLiteral("Katı Çevrimdışı Mod etkin")));

    // Toggle strict offline off and confirm start button enables without initiating HTTP calls
    cache.setStrictOffline(false);
    dialog.refreshAvailability();
    EXPECT_TRUE(start_btn->isEnabled());
    EXPECT_FALSE(banner->isVisible());
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Switch area mode to default home radius and verify estimate updates cleanly
    auto* home_radio = dialog.findChild<QRadioButton*>(QStringLiteral("homeRadiusRadio"));
    auto* radius_spin = dialog.findChild<QDoubleSpinBox*>(QStringLiteral("radiusKmSpin"));
    ASSERT_NE(home_radio, nullptr);
    ASSERT_NE(radius_spin, nullptr);
    home_radio->setChecked(true);
    radius_spin->setValue(2.0);
    EXPECT_FALSE(dialog.plannedTiles().isEmpty());
    EXPECT_EQ(cache.networkRequestCount(), 0);

    // Extreme zoom + large radius exceeds kMaxPrefetchTiles cap and disables start
    auto* min_zoom = dialog.findChild<QSpinBox*>(QStringLiteral("minZoomSpin"));
    auto* max_zoom = dialog.findChild<QSpinBox*>(QStringLiteral("maxZoomSpin"));
    ASSERT_NE(min_zoom, nullptr);
    ASSERT_NE(max_zoom, nullptr);
    radius_spin->setValue(10.0);
    min_zoom->setValue(16);
    max_zoom->setValue(19);
    EXPECT_TRUE(dialog.plannedTiles().isEmpty());
    EXPECT_FALSE(start_btn->isEnabled());
    EXPECT_EQ(cache.networkRequestCount(), 0);

    dialog.reject();
    cache.close();
}

TEST(TilePrefetchDialogTest, RecoversStateWhenStrictOfflineEnabledMidPrefetch) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());
    const QString db_path = temp_dir.filePath(QStringLiteral("mid_prefetch_offline.sqlite"));

    HoldingLoopbackTileServer server;
    ASSERT_TRUE(server.start());

    TileCache cache(db_path);
    ASSERT_TRUE(cache.open());
    cache.setStrictOffline(false);
    cache.setBaseUrlOverrideForTest(
        TileProvider::EsriSatellite,
        QStringLiteral("http://127.0.0.1:%1/tile/{z}/{y}/{x}.png").arg(server.port()));

    TilePrefetchDialog dialog(&cache,
                              TileProvider::EsriSatellite,
                              TileCache::kDefaultHomeLat,
                              TileCache::kDefaultHomeLon,
                              TileCache::kDefaultHomeLat,
                              TileCache::kDefaultHomeLon,
                              16);
    dialog.show();

    auto* min_zoom = dialog.findChild<QSpinBox*>(QStringLiteral("minZoomSpin"));
    auto* max_zoom = dialog.findChild<QSpinBox*>(QStringLiteral("maxZoomSpin"));
    auto* provider_combo = dialog.findChild<QComboBox*>(QStringLiteral("providerCombo"));
    auto* start_btn = dialog.findChild<QPushButton*>(QStringLiteral("startPrefetchButton"));
    auto* banner = dialog.findChild<QLabel*>(QStringLiteral("strictOfflineBanner"));
    auto* status_label = dialog.findChild<QLabel*>(QStringLiteral("statusLabel"));
    ASSERT_NE(min_zoom, nullptr);
    ASSERT_NE(max_zoom, nullptr);
    ASSERT_NE(provider_combo, nullptr);
    ASSERT_NE(start_btn, nullptr);
    ASSERT_NE(banner, nullptr);
    ASSERT_NE(status_label, nullptr);

    min_zoom->setValue(16);
    max_zoom->setValue(16);
    ASSERT_EQ(dialog.plannedTiles().size(), 1);
    ASSERT_TRUE(start_btn->isEnabled());

    // Start prefetch and wait until the local loopback HTTP request is in-flight & held
    start_btn->click();
    ASSERT_TRUE(QTest::qWaitFor([&]() { return server.heldCount() == 1; }, 2000));
    EXPECT_FALSE(start_btn->isEnabled());
    EXPECT_FALSE(provider_combo->isEnabled());
    EXPECT_TRUE(status_label->text().contains(QStringLiteral("İndiriliyor")));

    // Enable strict offline mid-prefetch: TileCache aborts replies without prefetchFinished
    cache.setStrictOffline(true);
    dialog.refreshAvailability();
    EXPECT_TRUE(banner->isVisible());
    EXPECT_TRUE(provider_combo->isEnabled());
    EXPECT_FALSE(start_btn->isEnabled());
    EXPECT_EQ(status_label->text(), QStringLiteral("Katı çevrimdışı mod nedeniyle durduruldu."));

    // Disable strict offline again: start button and inputs must recover cleanly
    cache.setStrictOffline(false);
    dialog.refreshAvailability();
    EXPECT_FALSE(banner->isVisible());
    EXPECT_TRUE(provider_combo->isEnabled());
    EXPECT_TRUE(start_btn->isEnabled());

    dialog.reject();
    cache.close();
}

TEST(MissionPanelTest, EditsWaypointsAndGeofencePreview) {
    sar::gcs::MavlinkSession session;
    sar::gcs::ParameterManager param_mgr(&session);
    sar::gcs::MissionManager mission_mgr(&session);
    sar::gcs::MissionPanel panel(&mission_mgr, &param_mgr);

    auto* status_lbl = panel.findChild<QLabel*>(QStringLiteral("missionStatusLabel"));
    auto* wp_toggle = panel.findChild<QPushButton*>(QStringLiteral("waypointEditToggle"));
    auto* apply_fence_btn = panel.findChild<QPushButton*>(QStringLiteral("applyGeofenceButton"));
    auto* fence_enable = panel.findChild<QCheckBox*>(QStringLiteral("fenceEnableCheck"));
    auto* fence_alt = panel.findChild<QDoubleSpinBox*>(QStringLiteral("fenceAltSpin"));
    auto* fence_radius = panel.findChild<QDoubleSpinBox*>(QStringLiteral("fenceRadiusSpin"));

    ASSERT_NE(status_lbl, nullptr);
    ASSERT_NE(wp_toggle, nullptr);
    ASSERT_NE(apply_fence_btn, nullptr);
    ASSERT_NE(fence_enable, nullptr);
    ASSERT_NE(fence_alt, nullptr);
    ASSERT_NE(fence_radius, nullptr);

    EXPECT_TRUE(status_lbl->text().contains(QStringLiteral("Henüz görev noktası yok")));

    QSignalSpy toggle_spy(&panel, &sar::gcs::MissionPanel::waypointEditModeToggled);
    QSignalSpy items_spy(&panel, &sar::gcs::MissionPanel::missionItemsUpdated);
    QSignalSpy fence_spy(&panel, &sar::gcs::MissionPanel::geofenceChanged);

    wp_toggle->setChecked(true);
    ASSERT_EQ(toggle_spy.count(), 1);
    EXPECT_TRUE(toggle_spy.at(0).at(0).toBool());

    panel.appendWaypoint(TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon);
    panel.appendWaypoint(40.906000, 29.279000);
    ASSERT_EQ(panel.items().size(), 2);
    EXPECT_EQ(panel.items().at(0).seq, 0U);
    EXPECT_TRUE(panel.items().at(0).current);
    EXPECT_EQ(panel.items().at(1).seq, 1U);
    EXPECT_FALSE(panel.items().at(1).current);
    EXPECT_GE(items_spy.count(), 2);

    auto* mission_table = panel.findChild<QTableWidget*>(QStringLiteral("missionTable"));
    auto* delete_btn = panel.findChild<QPushButton*>(QStringLiteral("deleteWaypointButton"));
    ASSERT_NE(mission_table, nullptr);
    ASSERT_NE(delete_btn, nullptr);
    mission_table->selectRow(0);
    delete_btn->click();
    ASSERT_EQ(panel.items().size(), 1);
    EXPECT_EQ(panel.items().at(0).seq, 0U);
    EXPECT_TRUE(panel.items().at(0).current);

    fence_enable->setChecked(true);
    fence_alt->setValue(120.0);
    fence_radius->setValue(350.0);
    apply_fence_btn->click();
    ASSERT_EQ(fence_spy.count(), 1);
    const auto cfg = fence_spy.at(0).at(0).value<GeofenceConfig>();
    EXPECT_TRUE(cfg.enabled);
    EXPECT_DOUBLE_EQ(cfg.max_alt_m, 120.0);
    EXPECT_DOUBLE_EQ(cfg.max_radius_m, 350.0);
}

TEST(MavlinkConsoleWidgetTest, LogsPrefixedSeveritiesAndMessageRates) {
    sar::gcs::MavlinkConsoleWidget console;
    auto* log_edit = console.findChild<QPlainTextEdit*>(QStringLiteral("statusLogEdit"));
    auto* rates_table = console.findChild<QTableWidget*>(QStringLiteral("ratesTable"));
    auto* clear_btn = console.findChild<QPushButton*>(QStringLiteral("clearConsoleButton"));
    ASSERT_NE(log_edit, nullptr);
    ASSERT_NE(rates_table, nullptr);
    ASSERT_NE(clear_btn, nullptr);

    EXPECT_TRUE(log_edit->toPlainText().contains(QStringLiteral("MAVLink STATUSTEXT akışı bekleniyor")));

    console.appendStatusText(sar::gcs::StatusLogEntry{1700000000000LL, 2U, QStringLiteral("Crit test")});
    console.appendStatusText(sar::gcs::StatusLogEntry{1700000001000LL, 4U, QStringLiteral("Warn test")});
    console.appendStatusText(sar::gcs::StatusLogEntry{1700000002000LL, 6U, QStringLiteral("Info test")});

    const QString text = log_edit->toPlainText();
    EXPECT_TRUE(text.contains(QStringLiteral("[CRIT]")));
    EXPECT_TRUE(text.contains(QStringLiteral("[WARN]")));
    EXPECT_TRUE(text.contains(QStringLiteral("[INFO]")));

    QHash<quint32, double> rates;
    rates.insert(0U, 1.0);
    rates.insert(30U, 10.0);
    console.updateMessageRates(rates);
    EXPECT_EQ(rates_table->rowCount(), 2);

    clear_btn->click();
    EXPECT_FALSE(log_edit->toPlainText().contains(QStringLiteral("Crit test")));
}

class InlineParamTransport final : public sar::gcs::IMavlinkTransport {
public:
    bool open(const sar::gcs::TransportConfig&) override { open_ = true; return true; }
    void close() override { open_ = false; }
    bool sendBytes(const QByteArray&) override { return open_; }
    [[nodiscard]] bool isOpen() const override { return open_; }
    [[nodiscard]] QString description() const override { return QStringLiteral("Inline"); }
    void inject(const QByteArray& bytes) { emit bytesReceived(bytes); }
private:
    bool open_{true};
};

TEST(ParameterPanelTest, PopulatesAndLiveFiltersParameters) {
    InlineParamTransport transport;
    sar::gcs::MavlinkSession session;
    session.attachTransport(&transport);

    sar::gcs::ParameterManager param_mgr(&session);
    sar::gcs::ParameterPanel panel(&param_mgr);

    auto* search = panel.findChild<QLineEdit*>(QStringLiteral("paramSearchEdit"));
    auto* table = panel.findChild<QTableWidget*>(QStringLiteral("paramTable"));
    auto* status = panel.findChild<QLabel*>(QStringLiteral("paramStatusLabel"));
    ASSERT_NE(search, nullptr);
    ASSERT_NE(table, nullptr);
    ASSERT_NE(status, nullptr);
    EXPECT_EQ(table->columnCount(), 4);
    EXPECT_TRUE(status->text().contains(QStringLiteral("Henüz parametre indirilmedi")));

    auto encodeParamMsg = [](const char* name, float value, quint16 idx, quint16 count) {
        mavlink_message_t msg{};
        mavlink_status_t tx{};
        char pid[16]{};
        const std::size_t name_len = std::min<std::size_t>(std::strlen(name), sizeof(pid));
        std::memcpy(pid, name, name_len);
        mavlink_msg_param_value_pack_status(1U, 1U, &tx, &msg, pid, value, MAV_PARAM_TYPE_REAL32, count, idx);
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buf{};
        const std::uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &msg);
        return QByteArray(reinterpret_cast<const char*>(buf.data()), static_cast<qsizetype>(len));
    };

    // Send vehicle heartbeat first so session targets sysid=1
    mavlink_message_t hb{};
    mavlink_status_t tx{};
    mavlink_msg_heartbeat_pack_status(1U, 1U, &tx, &hb, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0U, 5U, MAV_STATE_STANDBY);
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> hb_buf{};
    const std::uint16_t hb_len = mavlink_msg_to_send_buffer(hb_buf.data(), &hb);
    transport.inject(QByteArray(reinterpret_cast<const char*>(hb_buf.data()), static_cast<qsizetype>(hb_len)));

    param_mgr.requestAllParameters();
    transport.inject(encodeParamMsg("FENCE_ENABLE", 1.0f, 0, 3));
    transport.inject(encodeParamMsg("FENCE_RADIUS", 250.0f, 1, 3));
    transport.inject(encodeParamMsg("WPNAV_SPEED", 500.0f, 2, 3));

    ASSERT_EQ(table->rowCount(), 3);
    search->setText(QStringLiteral("FENCE_"));
    int visible_rows = 0;
    for (int r = 0; r < table->rowCount(); ++r) {
        if (!table->isRowHidden(r)) {
            ++visible_rows;
        }
    }
    EXPECT_EQ(visible_rows, 2);

    search->clear();
    visible_rows = 0;
    for (int r = 0; r < table->rowCount(); ++r) {
        if (!table->isRowHidden(r)) {
            ++visible_rows;
        }
    }
    EXPECT_EQ(visible_rows, 3);
    session.attachTransport(nullptr);
}

TEST(MainWindowTest, CreatesAllDocksSupportsTransportsAndFits1280x720) {
    EXPECT_TRUE(QCoreApplication::organizationName().isEmpty());

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    sar::gcs::MainWindow win(temp_dir.path());
    EXPECT_EQ(win.size(), QSize(1280, 720));
    ASSERT_NE(win.mapWidget(), nullptr);
    ASSERT_NE(win.mavlinkSession(), nullptr);
    ASSERT_NE(win.sessionDatabase(), nullptr);
    ASSERT_NE(win.tileCache(), nullptr);

    EXPECT_TRUE(win.sessionDatabase()->isOpen());
    EXPECT_TRUE(win.tileCache()->isOpen());
    EXPECT_NEAR(win.mapWidget()->center().lat_deg, TileCache::kDefaultHomeLat, 1e-5);
    EXPECT_NEAR(win.mapWidget()->center().lon_deg, TileCache::kDefaultHomeLon, 1e-5);
    EXPECT_EQ(win.mapWidget()->zoom(), 16);

    auto* sar_test_widget = new QLabel(QStringLiteral("SAR Overlay Placeholder"));
    win.addRightDockWidget(QStringLiteral("SAR Test"), sar_test_widget);

    const auto docks = win.findChildren<QDockWidget*>();
    bool has_left_dock = false;
    bool has_bottom_dock = false;
    bool has_right_dock = false;
    for (const QDockWidget* dock : docks) {
        const Qt::DockWidgetArea area = win.dockWidgetArea(const_cast<QDockWidget*>(dock));
        if (area == Qt::LeftDockWidgetArea) {
            has_left_dock = true;
        } else if (area == Qt::BottomDockWidgetArea) {
            has_bottom_dock = true;
        } else if (area == Qt::RightDockWidgetArea) {
            has_right_dock = true;
        }
    }
    EXPECT_TRUE(has_left_dock);
    EXPECT_TRUE(has_bottom_dock);
    EXPECT_TRUE(has_right_dock);

    auto* bottom_tabs = win.findChild<QTabWidget*>(QStringLiteral("operationalTabs"));
    ASSERT_NE(bottom_tabs, nullptr);
    ASSERT_EQ(bottom_tabs->count(), 3);
    EXPECT_EQ(bottom_tabs->tabText(0), QStringLiteral("Görev Planı"));
    EXPECT_EQ(bottom_tabs->tabText(1), QStringLiteral("Parametreler"));
    EXPECT_EQ(bottom_tabs->tabText(2), QStringLiteral("MAVLink Konsol"));

    auto* transport_combo = win.findChild<QComboBox*>(QStringLiteral("transportCombo"));
    ASSERT_NE(transport_combo, nullptr);
    ASSERT_EQ(transport_combo->count(), 3);
    EXPECT_EQ(transport_combo->itemText(0), QStringLiteral("UDP"));
    EXPECT_EQ(transport_combo->itemText(1), QStringLiteral("Serial (Micro-USB)"));
    EXPECT_EQ(transport_combo->itemText(2), QStringLiteral("TCP"));
    transport_combo->setCurrentIndex(0);
    transport_combo->setCurrentIndex(1);
    transport_combo->setCurrentIndex(2);
    transport_combo->setCurrentIndex(0);

    auto* offline_btn = win.findChild<QPushButton*>(QStringLiteral("offlineModeButton"));
    ASSERT_NE(offline_btn, nullptr);
    EXPECT_TRUE(offline_btn->isCheckable());
    const bool initial_offline = win.tileCache()->isStrictOffline();
    offline_btn->click();
    EXPECT_NE(win.tileCache()->isStrictOffline(), initial_offline);
    offline_btn->click();
    EXPECT_EQ(win.tileCache()->isStrictOffline(), initial_offline);

    auto* link_badge = win.findChild<QLabel*>(QStringLiteral("linkStateBadge"));
    ASSERT_NE(link_badge, nullptr);
    EXPECT_EQ(link_badge->text(), QStringLiteral("BAĞLI DEĞİL"));

    win.resize(1280, 720);
    win.show();
    QTest::qWait(20);

    const QPixmap rendered = win.grab();
    EXPECT_FALSE(rendered.isNull());
    EXPECT_EQ(rendered.size(), QSize(1280, 720));
}

TEST(MainWindowTest, ResetsPfdLinkStateWhenPendingTcpConnectCancelsOrFails) {
    EXPECT_TRUE(QCoreApplication::organizationName().isEmpty());

    QTcpServer probe_server;
    ASSERT_TRUE(probe_server.listen(QHostAddress::LocalHost, 0));
    const quint16 closed_port = probe_server.serverPort();
    probe_server.close();
    ASSERT_NE(closed_port, 0U);

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    sar::gcs::MainWindow win(temp_dir.path());
    auto* pfd_hud = win.findChild<PfdHudWidget*>();
    auto* transport_combo = win.findChild<QComboBox*>(QStringLiteral("transportCombo"));
    auto* tcp_host_edit = win.findChild<QLineEdit*>(QStringLiteral("tcpHostEdit"));
    auto* tcp_port_spin = win.findChild<QSpinBox*>(QStringLiteral("tcpPortSpin"));
    auto* connect_btn = win.findChild<QPushButton*>(QStringLiteral("connectButton"));
    auto* link_badge = win.findChild<QLabel*>(QStringLiteral("linkStateBadge"));

    ASSERT_NE(pfd_hud, nullptr);
    ASSERT_NE(transport_combo, nullptr);
    ASSERT_NE(tcp_host_edit, nullptr);
    ASSERT_NE(tcp_port_spin, nullptr);
    ASSERT_NE(connect_btn, nullptr);
    ASSERT_NE(link_badge, nullptr);

    const int tcp_idx = transport_combo->findData(static_cast<int>(sar::gcs::TransportType::Tcp));
    ASSERT_GE(tcp_idx, 0);
    transport_combo->setCurrentIndex(tcp_idx);
    tcp_host_edit->setText(QStringLiteral("127.0.0.1"));
    tcp_port_spin->setValue(static_cast<int>(closed_port));

    // 1. User cancels pending TCP connection ("Kes")
    connect_btn->click();
    EXPECT_EQ(pfd_hud->linkState(), LinkState::Connecting);
    EXPECT_EQ(connect_btn->text(), QStringLiteral("Kes"));
    EXPECT_EQ(link_badge->text(), QStringLiteral("BAĞLANIYOR..."));

    connect_btn->click();
    EXPECT_EQ(pfd_hud->linkState(), LinkState::Disconnected);
    EXPECT_EQ(connect_btn->text(), QStringLiteral("Bağlan"));
    EXPECT_EQ(link_badge->text(), QStringLiteral("BAĞLI DEĞİL"));

    // 2. Pending TCP connection fails with connection refusal on closed local port
    connect_btn->click();
    EXPECT_EQ(pfd_hud->linkState(), LinkState::Connecting);
    ASSERT_TRUE(QTest::qWaitFor(
        [&]() { return connect_btn->text() == QStringLiteral("Bağlan"); }, 6000));
    EXPECT_EQ(pfd_hud->linkState(), LinkState::Disconnected);
    EXPECT_EQ(link_badge->text(), QStringLiteral("BAĞLI DEĞİL"));
}

TEST(MainWindowTest, IntegratesSarBridgeOverlayPopupAndGtPickMode) {
    EXPECT_TRUE(QCoreApplication::organizationName().isEmpty());

    QTemporaryDir temp_dir1;
    QTemporaryDir temp_dir2;
    ASSERT_TRUE(temp_dir1.isValid());
    ASSERT_TRUE(temp_dir2.isValid());

    sar::gcs::MainWindow win1(temp_dir1.path());
    ASSERT_NE(win1.sarDetectionStore(), nullptr);
    EXPECT_TRUE(win1.sarDetectionStore()->isOpen());
    ASSERT_NE(win1.sarBridgeServer(), nullptr);
    ASSERT_NE(win1.sarPanel(), nullptr);
    ASSERT_NE(win1.detectionOverlay(), nullptr);

    // Verify SarPanel is hosted in a RightDockWidgetArea dock
    bool sar_panel_in_right_dock = false;
    for (QDockWidget* dock : win1.findChildren<QDockWidget*>()) {
        if (dock != nullptr && dock->widget() == win1.sarPanel() &&
            win1.dockWidgetArea(dock) == Qt::RightDockWidgetArea) {
            sar_panel_in_right_dock = true;
            break;
        }
    }
    EXPECT_TRUE(sar_panel_in_right_dock);

    // Verify non-fatal :14560 busy-port handling when a second MainWindow starts concurrently
    if (win1.sarBridgeServer()->isListening()) {
        EXPECT_EQ(win1.sarBridgeServer()->serverPort(), 14560U);
        auto* win1_badge =
            win1.sarPanel()->findChild<QLabel*>(QStringLiteral("sarServerStatusBadge"));
        ASSERT_NE(win1_badge, nullptr);
        EXPECT_EQ(win1_badge->text(), QStringLiteral("DİNLİYOR"));
        EXPECT_EQ(win1_badge->property("badge").toString(), QStringLiteral("info"));

        sar::gcs::MainWindow win2(temp_dir2.path());
        ASSERT_NE(win2.sarBridgeServer(), nullptr);
        ASSERT_NE(win2.sarPanel(), nullptr);
        EXPECT_FALSE(win2.sarBridgeServer()->isListening());

        auto* win2_badge =
            win2.sarPanel()->findChild<QLabel*>(QStringLiteral("sarServerStatusBadge"));
        ASSERT_NE(win2_badge, nullptr);
        EXPECT_EQ(win2_badge->text(), QStringLiteral("PORT MEŞGUL"));
        EXPECT_EQ(win2_badge->property("badge").toString(), QStringLiteral("danger"));
        ASSERT_NE(win2.statusBar(), nullptr);
        EXPECT_TRUE(win2.statusBar()->currentMessage().contains(QStringLiteral("14560")));
    } else {
        auto* win1_badge =
            win1.sarPanel()->findChild<QLabel*>(QStringLiteral("sarServerStatusBadge"));
        ASSERT_NE(win1_badge, nullptr);
        EXPECT_EQ(win1_badge->text(), QStringLiteral("PORT MEŞGUL"));
        EXPECT_EQ(win1_badge->property("badge").toString(), QStringLiteral("danger"));
    }

    // Restart SarBridgeServer on localhost:0 so live ingestion does not depend on :14560 state
    ASSERT_TRUE(win1.sarBridgeServer()->start(QHostAddress::LocalHost, 0));
    const quint16 sar_port = win1.sarBridgeServer()->serverPort();
    ASSERT_NE(sar_port, 0U);

    win1.resize(1280, 720);
    win1.show();
    QTest::qWait(20);

    QTcpSocket client;
    client.connectToHost(QHostAddress::LocalHost, sar_port);
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client.state() == QAbstractSocket::ConnectedState &&
               win1.sarBridgeServer()->hasClient();
    }, 2000));

    // Encode a real JPEG image + SHA-256 and send DETECTION_EVENT centered at default home
    QImage det_img(160, 120, QImage::Format_RGB32);
    det_img.fill(QColor(24, 30, 26));
    {
        QPainter p(&det_img);
        p.fillRect(QRect(56, 36, 24, 30), QColor(230, 230, 230));
    }
    QByteArray jpeg_bytes;
    QBuffer jpeg_buf(&jpeg_bytes);
    ASSERT_TRUE(jpeg_buf.open(QIODevice::WriteOnly));
    ASSERT_TRUE(det_img.save(&jpeg_buf, "JPG", 92));
    ASSERT_FALSE(jpeg_bytes.isEmpty());

    sar::msg::DetectionEvent ev{};
    ev.event_uuid = "mw-sar-evt-001";
    ev.track_id = 3;
    ev.ts_capture_ms = 1'700'000'200'000LL;
    ev.ts_send_ms = 1'700'000'200'040LL;
    ev.vehicle_lat = TileCache::kDefaultHomeLat;
    ev.vehicle_lon = TileCache::kDefaultHomeLon;
    ev.rel_alt_m = 30.0;
    ev.yaw_deg = 90.0;
    ev.roll_deg = 0.0;
    ev.pitch_deg = -2.0;
    ev.target_lat = TileCache::kDefaultHomeLat;
    ev.target_lon = TileCache::kDefaultHomeLon;
    ev.camera_mount = sar::geo::CameraMount{-75.0, 0.0, 0.0, sar::geo::MountFrame::BodyFixed};
    ev.confidence = 0.89;
    ev.bbox_norm = sar::geo::NormalizedBbox{0.35, 0.30, 0.15, 0.25};
    ev.geo_mode = sar::geo::ProjectionMode::AttitudeCompensated;
    ev.model_name = "yolo11n_sar";
    ev.jpeg_size = static_cast<std::uint32_t>(jpeg_bytes.size());
    ev.payload_sha256 = QString::fromLatin1(
        QCryptographicHash::hash(jpeg_bytes, QCryptographicHash::Sha256).toHex())
                            .toStdString();

    const auto json_res = sar::msg::serializeDetectionEvent(ev);
    ASSERT_TRUE(json_res.ok()) << json_res.error.message;
    const auto framed = sar::wire::encodeFrame(
        sar::wire::MessageType::DetectionEvent,
        *json_res.value,
        std::span<const std::uint8_t>(
            reinterpret_cast<const std::uint8_t*>(jpeg_bytes.constData()),
            static_cast<std::size_t>(jpeg_bytes.size())));
    ASSERT_TRUE(framed.ok()) << framed.error.message;

    const QByteArray wire_bytes(reinterpret_cast<const char*>(framed.value->data()),
                                static_cast<qsizetype>(framed.value->size()));
    ASSERT_EQ(client.write(wire_bytes), wire_bytes.size());
    client.flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return win1.sarDetectionStore()->targets().size() == 1;
    }, 2000));

    auto* targets_table = win1.sarPanel()->findChild<QTableWidget*>(QStringLiteral("sarTargetsTable"));
    ASSERT_NE(targets_table, nullptr);
    EXPECT_EQ(targets_table->rowCount(), 1);
    EXPECT_TRUE(win1.statusBar()->currentMessage().contains(QStringLiteral("#1")));

    // Click pin #1 on the map to select it in SarPanel and open PinPopupDialog
    const QPoint pin_px = win1.mapWidget()
                              ->currentProjection()
                              .geoToScreen(sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon})
                              .toPoint();
    QTest::mouseClick(win1.mapWidget(), Qt::LeftButton, Qt::NoModifier, pin_px);

    EXPECT_EQ(win1.detectionOverlay()->selectedTargetId(), std::optional<std::uint32_t>{1U});
    EXPECT_EQ(targets_table->currentRow(), 0);

    auto* popup = win1.findChild<sar::gcs::PinPopupDialog*>();
    ASSERT_NE(popup, nullptr);
    EXPECT_TRUE(popup->isVisible());
    EXPECT_EQ(popup->targetId(), 1U);
    EXPECT_FALSE(popup->fullImagePixmap().isNull());
    EXPECT_FALSE(popup->roiImagePixmap().isNull());

    auto* vlm_btn = popup->findChild<QPushButton*>(QStringLiteral("requestVlmButton"));
    ASSERT_NE(vlm_btn, nullptr);
    EXPECT_FALSE(vlm_btn->isEnabled()); // Plan B: Gemma 4 GGUF absent in temp test dir
    popup->setVlmAvailable(true);
    EXPECT_TRUE(vlm_btn->isEnabled());
    vlm_btn->click();
    EXPECT_TRUE(win1.statusBar()->currentMessage().contains(QStringLiteral("VLM")));

    auto* confirm_btn = popup->findChild<QPushButton*>(QStringLiteral("confirmButton"));
    ASSERT_NE(confirm_btn, nullptr);
    confirm_btn->click();

    const auto updated_target = win1.sarDetectionStore()->targetById(1U);
    ASSERT_TRUE(updated_target.has_value());
    EXPECT_EQ(updated_target->operator_status, sar::gcs::OperatorStatus::Confirmed);
    ASSERT_NE(targets_table->item(0, 1), nullptr);
    EXPECT_EQ(targets_table->item(0, 1)->text(), QStringLiteral("Onaylı"));
    popup->close();

    // GT map-pick roundtrip: intercepts single left click even when waypointEditMode is active
    auto* sar_tabs = win1.sarPanel()->findChild<QTabWidget*>(QStringLiteral("sarTabs"));
    auto* gt_pick_btn = win1.sarPanel()->findChild<QPushButton*>(QStringLiteral("gtPickMapButton"));
    auto* gt_lat_spin = win1.sarPanel()->findChild<QDoubleSpinBox*>(QStringLiteral("gtLatSpin"));
    auto* gt_lon_spin = win1.sarPanel()->findChild<QDoubleSpinBox*>(QStringLiteral("gtLonSpin"));
    auto* mission_panel = win1.findChild<sar::gcs::MissionPanel*>();
    auto* mission_mgr = win1.findChild<sar::gcs::MissionManager*>();
    ASSERT_NE(sar_tabs, nullptr);
    ASSERT_NE(gt_pick_btn, nullptr);
    ASSERT_NE(gt_lat_spin, nullptr);
    ASSERT_NE(gt_lon_spin, nullptr);
    ASSERT_NE(mission_panel, nullptr);
    ASSERT_NE(mission_mgr, nullptr);

    sar_tabs->setCurrentIndex(2);
    gt_pick_btn->click();
    EXPECT_TRUE(gt_pick_btn->isChecked());
    EXPECT_TRUE(win1.detectionOverlay()->isGtPickMode());

    win1.mapWidget()->setWaypointEditMode(true);
    ASSERT_TRUE(win1.mapWidget()->waypointEditMode());

    const QPoint pick_px(win1.mapWidget()->width() / 2 + 45,
                         win1.mapWidget()->height() / 2 - 35);
    const sar::geo::GeoPoint expected_gt =
        win1.mapWidget()->currentProjection().screenToGeo(QPointF(pick_px));

    QTest::mouseClick(win1.mapWidget(), Qt::LeftButton, Qt::NoModifier, pick_px);

    EXPECT_FALSE(win1.detectionOverlay()->isGtPickMode());
    EXPECT_FALSE(gt_pick_btn->isChecked());
    EXPECT_NEAR(gt_lat_spin->value(), expected_gt.lat_deg, 1e-6);
    EXPECT_NEAR(gt_lon_spin->value(), expected_gt.lon_deg, 1e-6);
    EXPECT_TRUE(mission_panel->items().isEmpty());
    EXPECT_TRUE(mission_mgr->items().isEmpty());
}

TEST(MainWindowTest, PersistsLayoutVersion3WithSarDock) {
    EXPECT_TRUE(QCoreApplication::organizationName().isEmpty());

    struct ScopedIniSettings final {
        QString prev_org{QCoreApplication::organizationName()};
        QString prev_app{QCoreApplication::applicationName()};
        QSettings::Format prev_fmt{QSettings::defaultFormat()};

        explicit ScopedIniSettings(const QString& dir) {
            QSettings::setDefaultFormat(QSettings::IniFormat);
            QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, dir);
            QCoreApplication::setOrganizationName(QStringLiteral("SarGcsTest"));
            QCoreApplication::setApplicationName(QStringLiteral("SarGcsLayoutTest"));
        }

        ~ScopedIniSettings() {
            QCoreApplication::setOrganizationName(prev_org);
            QCoreApplication::setApplicationName(prev_app);
            QSettings::setDefaultFormat(prev_fmt);
        }
    };

    QTemporaryDir settings_dir;
    QTemporaryDir data_dir;
    ASSERT_TRUE(settings_dir.isValid());
    ASSERT_TRUE(data_dir.isValid());

    ScopedIniSettings ini_guard(settings_dir.path());
    {
        sar::gcs::MainWindow win(data_dir.path());
        win.close();
    }

    QSettings settings;
    EXPECT_EQ(settings.value(QStringLiteral("window/layoutVersion"), 0).toInt(), 3);

    {
        sar::gcs::MainWindow win_restored(data_dir.path());
        EXPECT_NE(win_restored.sarPanel(), nullptr);
        win_restored.close();
    }
}

TEST(MainWindowTest, VlmIsOffByDefaultAndToggleableOnDemand) {
    QTemporaryDir data_dir;
    ASSERT_TRUE(data_dir.isValid());

    sar::gcs::MainWindow win(data_dir.path());
    ASSERT_NE(win.vlmSupervisor(), nullptr);
    EXPECT_EQ(win.vlmSupervisor()->state(), sar::gcs::VlmServerState::Stopped);

    auto* vlm_btn = win.findChild<QPushButton*>(QStringLiteral("vlmToggleButton"));
    ASSERT_NE(vlm_btn, nullptr);
    EXPECT_TRUE(vlm_btn->isCheckable());
    EXPECT_FALSE(vlm_btn->isChecked());
    EXPECT_EQ(vlm_btn->text(), QStringLiteral("VLM: Kapalı"));

    vlm_btn->click();
    EXPECT_EQ(win.vlmSupervisor()->state(), sar::gcs::VlmServerState::Unavailable);
    EXPECT_FALSE(vlm_btn->isChecked());
    EXPECT_EQ(vlm_btn->text(), QStringLiteral("VLM: Kapalı"));
    EXPECT_TRUE(win.statusBar()->currentMessage().contains(QStringLiteral("VLM")));

    win.close();
}

} // namespace
