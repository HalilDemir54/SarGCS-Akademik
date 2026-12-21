#include "ui/main_window.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <QCloseEvent>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QHostAddress>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStatusBar>
#include <QStringList>
#include <QStyle>
#include <QTabWidget>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include "core/comms/serial_transport.hpp"
#include "core/comms/tcp_transport.hpp"
#include "core/comms/transport.hpp"
#include "core/comms/udp_transport.hpp"
#include "core/map/tile_cache.hpp"
#include "core/mavlink/failsafe_monitor.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/mission_manager.hpp"
#include "core/mavlink/parameter_manager.hpp"
#include "core/sar/sar_bridge_server.hpp"
#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "core/storage/session_database.hpp"
#include "vlm/vlm_supervisor.hpp"
#include "vlm/vlm_utils.hpp"
#include "vlm/vlm_worker.hpp"
#include "ui/detection_pin_overlay.hpp"
#include "ui/failsafe_banner_widget.hpp"
#include "ui/live_camera_widget.hpp"
#include "ui/mavlink_console_widget.hpp"
#include "ui/mission_panel.hpp"
#include "ui/offline_map_widget.hpp"
#include "ui/parameter_panel.hpp"
#include "ui/pfd_hud_widget.hpp"
#include "ui/pin_popup_dialog.hpp"
#include "ui/sar_panel.hpp"
#include "ui/telemetry_panel.hpp"
#include "ui/tile_prefetch_dialog.hpp"

namespace sar::gcs {

namespace {

constexpr std::array<qint32, 5> kStandardBaudRates{57600, 115200, 230400, 500000, 921600};

const char* badgeRoleForLinkState(LinkState state) noexcept {
    switch (state) {
        case LinkState::Disconnected: return "muted";
        case LinkState::Connecting:   return "warning";
        case LinkState::Connected:    return "success";
        case LinkState::LinkLost:     return "danger";
    }
    return "muted";
}

void setBadgeVisual(QLabel* label, const QString& text, const char* role) {
    if (label == nullptr) {
        return;
    }
    label->setText(text);
    label->setProperty("badge", QString::fromLatin1(role));
    if (label->style() != nullptr) {
        label->style()->unpolish(label);
        label->style()->polish(label);
    }
}

bool isFiniteNonZeroCoordinate(const sar::geo::GeoPoint& pt) noexcept {
    if (!std::isfinite(pt.lat_deg) || !std::isfinite(pt.lon_deg)) {
        return false;
    }
    if (pt.lat_deg < -90.0 || pt.lat_deg > 90.0 || pt.lon_deg < -180.0 || pt.lon_deg > 180.0) {
        return false;
    }
    return std::abs(pt.lat_deg) > 1e-6 || std::abs(pt.lon_deg) > 1e-6;
}

QString resolveBaseDataDir(const QString& explicit_dir) {
    const QString trimmed = explicit_dir.trimmed();
    if (!trimmed.isEmpty()) {
        return trimmed;
    }
    return QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("data"));
}

} // namespace

MainWindow::MainWindow(const QString& data_dir, QWidget* parent)
    : QMainWindow(parent)
    , data_dir_(resolveBaseDataDir(data_dir)) {
    setWindowTitle(QStringLiteral("SAR-GCS — ArduCopter & Arama Kurtarma Yer Kontrol İstasyonu"));

    const QDir base_dir(data_dir_);
    const QString tile_db_path = base_dir.filePath(QStringLiteral("map_tiles/tiles.sqlite"));
    const QString session_db_path = base_dir.filePath(QStringLiteral("sessions/sar_gcs_sessions.sqlite"));

    tile_cache_ = new TileCache(tile_db_path, this);
    const bool tiles_ok = tile_cache_->open();

    session_db_ = new SessionDatabase(session_db_path, this);
    const bool sessions_ok = session_db_->open();

    sar_store_ = new SarDetectionStore(
        base_dir.filePath(QStringLiteral("sessions/sar_detections.sqlite")),
        base_dir.filePath(QStringLiteral("captures")),
        this);
    const bool sar_store_ok = sar_store_->open();

    sar_bridge_ = new SarBridgeServer(sar_store_, this);
    sar_bridge_->setSessionIdProvider([this]() -> qint64 {
        return session_db_ != nullptr ? session_db_->activeSessionId() : 0;
    });

    vlm_supervisor_ = new VlmSupervisor(this);
    vlm_worker_ = new VlmWorker(this);
    const VlmConfig vlm_cfg = discoverVlmConfig({
        QCoreApplication::applicationDirPath(),
        QDir::currentPath(),
        QDir(data_dir_).absolutePath(),
    });
    vlm_supervisor_->setConfig(vlm_cfg);
    vlm_worker_->setEndpoint(vlm_supervisor_->chatCompletionsUrl());
    vlm_worker_->setTimeoutMs(vlm_cfg.request_timeout_ms);
    vlm_worker_->setRoiSettings(vlm_cfg.roi_max_dim_px, vlm_cfg.roi_margin_ratio);

    session_ = new MavlinkSession(this);
    failsafe_monitor_ = new FailsafeMonitor(this);
    reconnect_timer_ = new QTimer(this);
    reconnect_timer_->setSingleShot(true);
    reconnect_timer_->setInterval(2500);
    param_mgr_ = new ParameterManager(session_, this);
    mission_mgr_ = new MissionManager(session_, this);

    udp_transport_ = new UdpTransport(this);
    serial_transport_ = new SerialTransport(this);
    tcp_transport_ = new TcpTransport(this);

    auto* central_container = new QWidget(this);
    auto* central_layout = new QVBoxLayout(central_container);
    central_layout->setContentsMargins(0, 0, 0, 0);
    central_layout->setSpacing(0);

    failsafe_banner_ = new FailsafeBannerWidget(central_container);
    map_widget_ = new OfflineMapWidget(tile_cache_, central_container);
    central_layout->addWidget(failsafe_banner_);
    central_layout->addWidget(map_widget_, 1);
    setCentralWidget(central_container);

    sar_overlay_ = new DetectionPinOverlay(sar_store_, map_widget_, this);
    map_widget_->addOverlay(sar_overlay_);

    setupToolbar();
    setupDocks();
    connectSignals();

    refreshSerialPorts();
    updateLinkBadge(LinkState::Disconnected);
    resize(1280, 720);
    loadSettings();

    QString sar_err;
    const bool sar_bridge_ok = sar_bridge_->start(QHostAddress::AnyIPv4, 14560, &sar_err);
    if (sar_bridge_ok) {
        sar_panel_->syncServerStatus(
            true, sar_bridge_->serverPort(), QStringLiteral("DİNLİYOR"), "info");
    } else {
        sar_panel_->syncServerStatus(false, 14560, QStringLiteral("PORT MEŞGUL"), "danger");
    }

    QStringList startup_msgs;
    if (!tiles_ok || !sessions_ok || !sar_store_ok) {
        if (!tiles_ok || !sessions_ok) {
            startup_msgs.append(QStringLiteral("Uyarı: Yerel SQLite veritabanı tam açılamadı."));
        }
        if (!sar_store_ok) {
            startup_msgs.append(QStringLiteral("Uyarı: SAR tespit veritabanı açılamadı."));
        }
    } else {
        startup_msgs.append(
            QStringLiteral("Hazır — Varsayılan Merkez (40.905125, 29.277744) | Z16"));
    }
    if (!sar_bridge_ok) {
        startup_msgs.append(
            QStringLiteral("Uyarı: SAR TCP :14560 portu meşgul (%1).")
                .arg(sar_err.trimmed().isEmpty() ? QStringLiteral("dinlenemedi")
                                                 : sar_err.trimmed()));
    }
    statusBar()->showMessage(startup_msgs.join(QStringLiteral(" | ")));
}

MainWindow::~MainWindow() {
    shutdownCleanly();
}

OfflineMapWidget* MainWindow::mapWidget() const noexcept {
    return map_widget_;
}

MavlinkSession* MainWindow::mavlinkSession() const noexcept {
    return session_;
}

SessionDatabase* MainWindow::sessionDatabase() const noexcept {
    return session_db_;
}

TileCache* MainWindow::tileCache() const noexcept {
    return tile_cache_;
}

SarDetectionStore* MainWindow::sarDetectionStore() const noexcept {
    return sar_store_;
}

SarBridgeServer* MainWindow::sarBridgeServer() const noexcept {
    return sar_bridge_;
}

SarPanel* MainWindow::sarPanel() const noexcept {
    return sar_panel_;
}

DetectionPinOverlay* MainWindow::detectionOverlay() const noexcept {
    return sar_overlay_;
}

FailsafeMonitor* MainWindow::failsafeMonitor() const noexcept {
    return failsafe_monitor_;
}

FailsafeBannerWidget* MainWindow::failsafeBanner() const noexcept {
    return failsafe_banner_;
}

LiveCameraWidget* MainWindow::liveCameraWidget() const noexcept {
    return live_camera_widget_;
}

VlmSupervisor* MainWindow::vlmSupervisor() const noexcept {
    return vlm_supervisor_;
}

VlmWorker* MainWindow::vlmWorker() const noexcept {
    return vlm_worker_;
}

void MainWindow::addRightDockWidget(const QString& title, QWidget* widget) {
    if (widget == nullptr) {
        return;
    }

    auto* dock = new QDockWidget(title, this);
    dock->setObjectName(QStringLiteral("rightDock_%1").arg(right_docks_.size()));
    dock->setAllowedAreas(Qt::RightDockWidgetArea | Qt::LeftDockWidgetArea);
    dock->setWidget(widget);
    addDockWidget(Qt::RightDockWidgetArea, dock);

    QDockWidget* anchor = nullptr;
    for (const auto& existing : right_docks_) {
        if (!existing.isNull()) {
            anchor = existing.data();
        }
    }
    if (anchor != nullptr) {
        tabifyDockWidget(anchor, dock);
    } else {
        resizeDocks({dock}, {310}, Qt::Horizontal);
    }
    right_docks_.push_back(dock);
}

void MainWindow::closeEvent(QCloseEvent* event) {
    saveSettings();
    shutdownCleanly();
    QMainWindow::closeEvent(event);
}

void MainWindow::setupToolbar() {
    auto* toolbar = addToolBar(QStringLiteral("Bağlantı ve Operasyonlar"));
    toolbar->setObjectName(QStringLiteral("mainToolbar"));
    toolbar->setMovable(false);

    transport_combo_ = new QComboBox(toolbar);
    transport_combo_->setObjectName(QStringLiteral("transportCombo"));
    transport_combo_->addItem(QStringLiteral("UDP"), static_cast<int>(TransportType::Udp));
    transport_combo_->addItem(QStringLiteral("Serial (Micro-USB)"), static_cast<int>(TransportType::Serial));
    transport_combo_->addItem(QStringLiteral("TCP"), static_cast<int>(TransportType::Tcp));
    transport_combo_->setMaximumWidth(145);
    toolbar->addWidget(transport_combo_);

    transport_stack_ = new QStackedWidget(toolbar);
    transport_stack_->setObjectName(QStringLiteral("transportStack"));
    transport_stack_->setSizePolicy(QSizePolicy::Maximum, QSizePolicy::Fixed);

    // Page 0: UDP
    auto* udp_page = new QWidget(transport_stack_);
    auto* udp_layout = new QHBoxLayout(udp_page);
    udp_layout->setContentsMargins(2, 0, 2, 0);
    udp_layout->setSpacing(4);

    udp_host_edit_ = new QLineEdit(QStringLiteral("0.0.0.0"), udp_page);
    udp_host_edit_->setObjectName(QStringLiteral("udpHostEdit"));
    udp_host_edit_->setMaximumWidth(105);
    udp_host_edit_->setPlaceholderText(QStringLiteral("Host / Bind IP"));

    udp_port_spin_ = new QSpinBox(udp_page);
    udp_port_spin_->setObjectName(QStringLiteral("udpPortSpin"));
    udp_port_spin_->setRange(1, 65535);
    udp_port_spin_->setValue(14550);
    udp_port_spin_->setMaximumWidth(70);

    udp_layout->addWidget(udp_host_edit_);
    udp_layout->addWidget(udp_port_spin_);
    transport_stack_->addWidget(udp_page);

    // Page 1: Serial (Micro-USB)
    auto* serial_page = new QWidget(transport_stack_);
    auto* serial_layout = new QHBoxLayout(serial_page);
    serial_layout->setContentsMargins(2, 0, 2, 0);
    serial_layout->setSpacing(4);

    serial_port_combo_ = new QComboBox(serial_page);
    serial_port_combo_->setObjectName(QStringLiteral("serialPortCombo"));
    serial_port_combo_->setMinimumWidth(105);
    serial_port_combo_->setMaximumWidth(135);

    refresh_ports_button_ = new QPushButton(QStringLiteral("Yenile"), serial_page);
    refresh_ports_button_->setObjectName(QStringLiteral("refreshPortsButton"));

    baud_combo_ = new QComboBox(serial_page);
    baud_combo_->setObjectName(QStringLiteral("baudCombo"));
    for (const qint32 baud : kStandardBaudRates) {
        baud_combo_->addItem(QString::number(baud), baud);
    }
    const int default_baud_idx = baud_combo_->findData(115200);
    if (default_baud_idx >= 0) {
        baud_combo_->setCurrentIndex(default_baud_idx);
    }

    serial_layout->addWidget(serial_port_combo_);
    serial_layout->addWidget(refresh_ports_button_);
    serial_layout->addWidget(baud_combo_);
    transport_stack_->addWidget(serial_page);

    // Page 2: TCP
    auto* tcp_page = new QWidget(transport_stack_);
    auto* tcp_layout = new QHBoxLayout(tcp_page);
    tcp_layout->setContentsMargins(2, 0, 2, 0);
    tcp_layout->setSpacing(4);

    tcp_host_edit_ = new QLineEdit(QStringLiteral("127.0.0.1"), tcp_page);
    tcp_host_edit_->setObjectName(QStringLiteral("tcpHostEdit"));
    tcp_host_edit_->setMaximumWidth(105);
    tcp_host_edit_->setPlaceholderText(QStringLiteral("TCP Host"));

    tcp_port_spin_ = new QSpinBox(tcp_page);
    tcp_port_spin_->setObjectName(QStringLiteral("tcpPortSpin"));
    tcp_port_spin_->setRange(1, 65535);
    tcp_port_spin_->setValue(5760);
    tcp_port_spin_->setMaximumWidth(70);

    tcp_layout->addWidget(tcp_host_edit_);
    tcp_layout->addWidget(tcp_port_spin_);
    transport_stack_->addWidget(tcp_page);

    toolbar->addWidget(transport_stack_);

    connect_button_ = new QPushButton(QStringLiteral("Bağlan"), toolbar);
    connect_button_->setObjectName(QStringLiteral("connectButton"));
    connect_button_->setProperty("role", QStringLiteral("primary"));
    toolbar->addWidget(connect_button_);

    link_badge_ = new QLabel(toolbar);
    link_badge_->setObjectName(QStringLiteral("linkStateBadge"));
    link_badge_->setAlignment(Qt::AlignCenter);
    link_badge_->setMinimumWidth(104);
    toolbar->addWidget(link_badge_);

    toolbar->addSeparator();

    offline_mode_button_ = new QPushButton(QStringLiteral("Offline Mod"), toolbar);
    offline_mode_button_->setObjectName(QStringLiteral("offlineModeButton"));
    offline_mode_button_->setCheckable(true);
    toolbar->addWidget(offline_mode_button_);

    prefetch_button_ = new QPushButton(QStringLiteral("Harita Alanı İndir"), toolbar);
    prefetch_button_->setObjectName(QStringLiteral("prefetchButton"));
    toolbar->addWidget(prefetch_button_);

    export_csv_button_ = new QPushButton(QStringLiteral("CSV Dışa Aktar"), toolbar);
    export_csv_button_->setObjectName(QStringLiteral("exportCsvButton"));
    toolbar->addWidget(export_csv_button_);

    vlm_toggle_button_ = new QPushButton(QStringLiteral("VLM: Kapalı"), toolbar);
    vlm_toggle_button_->setObjectName(QStringLiteral("vlmToggleButton"));
    vlm_toggle_button_->setCheckable(true);
    vlm_toggle_button_->setChecked(false);
    vlm_toggle_button_->setToolTip(QStringLiteral(
        "Yerel Gemma 4 E4B VLM sunucusunu aç/kapat (görev dışı testlerde kapalı tutarak RAM tasarrufu sağlayın)"));
    toolbar->addWidget(vlm_toggle_button_);

    toolbar->addSeparator();

    panels_menu_ = new QMenu(QStringLiteral("Görünüm"), this);
    panels_menu_->setObjectName(QStringLiteral("panelsMenu"));
    menuBar()->addMenu(panels_menu_);

    panels_button_ = new QPushButton(QStringLiteral("Paneller"), toolbar);
    panels_button_->setObjectName(QStringLiteral("panelsButton"));
    panels_button_->setMenu(panels_menu_);
    toolbar->addWidget(panels_button_);
}

void MainWindow::setupDocks() {
    // Left Cockpit Dock: PFD/HUD + Scrollable Telemetry & Flight Controls
    left_dock_ = new QDockWidget(QStringLiteral("Uçuş Verisi"), this);
    left_dock_->setObjectName(QStringLiteral("flightDataDock"));
    left_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);

    auto* left_container = new QWidget(left_dock_);
    auto* left_layout = new QVBoxLayout(left_container);
    left_layout->setContentsMargins(4, 4, 4, 4);
    left_layout->setSpacing(6);

    pfd_hud_ = new PfdHudWidget(left_container);
    pfd_hud_->setMinimumHeight(200);
    pfd_hud_->setMaximumHeight(215);
    left_layout->addWidget(pfd_hud_);

    auto* scroll = new QScrollArea(left_container);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    telemetry_panel_ = new TelemetryPanel(scroll);
    scroll->setWidget(telemetry_panel_);
    left_layout->addWidget(scroll, 1);

    left_dock_->setWidget(left_container);
    addDockWidget(Qt::LeftDockWidgetArea, left_dock_);
    resizeDocks({left_dock_}, {322}, Qt::Horizontal);

    // Bottom Operational Dock: 3 tabs (Mission, Parameters, MAVLink Console)
    bottom_dock_ = new QDockWidget(QStringLiteral("Operasyonel Konsol"), this);
    bottom_dock_->setObjectName(QStringLiteral("operationalConsoleDock"));
    bottom_dock_->setAllowedAreas(Qt::BottomDockWidgetArea | Qt::TopDockWidgetArea);

    auto* tabs = new QTabWidget(bottom_dock_);
    tabs->setObjectName(QStringLiteral("operationalTabs"));

    mission_panel_ = new MissionPanel(mission_mgr_, param_mgr_, tabs);
    parameter_panel_ = new ParameterPanel(param_mgr_, tabs);
    mavlink_console_ = new MavlinkConsoleWidget(tabs);

    tabs->addTab(mission_panel_, QStringLiteral("Görev Planı"));
    tabs->addTab(parameter_panel_, QStringLiteral("Parametreler"));
    tabs->addTab(mavlink_console_, QStringLiteral("MAVLink Konsol"));

    bottom_dock_->setWidget(tabs);
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::BottomDockWidgetArea);
    addDockWidget(Qt::BottomDockWidgetArea, bottom_dock_);
    resizeDocks({bottom_dock_}, {225}, Qt::Vertical);

    // Right SAR Operational Dock + Live Pi 5 Camera Dock (SAR stays raised by default)
    sar_panel_ = new SarPanel(sar_store_, sar_bridge_, this);
    addRightDockWidget(QStringLiteral("SAR Tespit & Pi 5"), sar_panel_);
    live_camera_widget_ = new LiveCameraWidget(this);
    addRightDockWidget(QStringLiteral("Canlı Kamera (Pi 5)"), live_camera_widget_);
    if (!right_docks_.isEmpty() && !right_docks_.first().isNull()) {
        right_docks_.first()->raise();
    }

    // Populate "Görünüm" / "Paneller" menu so any accidentally closed dock can be restored
    if (panels_menu_ != nullptr) {
        panels_menu_->clear();
        if (left_dock_ != nullptr) {
            panels_menu_->addAction(left_dock_->toggleViewAction());
        }
        if (bottom_dock_ != nullptr) {
            panels_menu_->addAction(bottom_dock_->toggleViewAction());
        }
        for (const auto& dock : right_docks_) {
            if (!dock.isNull()) {
                panels_menu_->addAction(dock->toggleViewAction());
            }
        }
        panels_menu_->addSeparator();
        QAction* show_all = panels_menu_->addAction(QStringLiteral("Tüm Panelleri Göster"));
        connect(show_all, &QAction::triggered, this, [this]() {
            if (left_dock_ != nullptr) {
                left_dock_->show();
            }
            if (bottom_dock_ != nullptr) {
                bottom_dock_->show();
            }
            for (const auto& dock : right_docks_) {
                if (!dock.isNull()) {
                    dock->show();
                }
            }
            if (!right_docks_.isEmpty() && !right_docks_.first().isNull()) {
                right_docks_.first()->raise();
            }
        });
    }
}

void MainWindow::connectSignals() {
    connect(transport_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int idx) {
                if (idx >= 0 && idx < transport_stack_->count()) {
                    transport_stack_->setCurrentIndex(idx);
                }
            });

    connect(refresh_ports_button_, &QPushButton::clicked, this, &MainWindow::refreshSerialPorts);
    connect(connect_button_, &QPushButton::clicked, this, &MainWindow::toggleConnection);
    connect(reconnect_timer_, &QTimer::timeout, this, &MainWindow::attemptReconnect);

    connect(failsafe_monitor_, &FailsafeMonitor::alertsChanged, this,
            [this](const QList<FailsafeAlert>& alerts, FailsafeSeverity highest) {
                if (failsafe_banner_ != nullptr) {
                    failsafe_banner_->setAlerts(alerts, highest, session_->linkState());
                }
            });
    connect(failsafe_banner_, &FailsafeBannerWidget::clearRequested,
            failsafe_monitor_, &FailsafeMonitor::clearLatchedMessages);

    connect(offline_mode_button_, &QPushButton::toggled, this, [this](bool checked) {
        if (tile_cache_ != nullptr) {
            tile_cache_->setStrictOffline(checked);
        }
        if (map_widget_ != nullptr) {
            map_widget_->update();
        }
        statusBar()->showMessage(
            checked ? QStringLiteral("Katı Çevrimdışı Mod etkin — ağ isteği yapılmayacak.")
                    : QStringLiteral("Çevrimiçi harita indirme etkin."));
    });

    connect(prefetch_button_, &QPushButton::clicked, this, &MainWindow::handlePrefetchRequest);
    connect(export_csv_button_, &QPushButton::clicked, this, &MainWindow::handleExportCsvRequest);
    connect(vlm_toggle_button_, &QPushButton::clicked, this, &MainWindow::handleVlmToggleClicked);

    auto onTransportError = [this](const QString& err) {
        if (sender() != active_transport_) {
            return;
        }
        statusBar()->showMessage(QStringLiteral("Bağlantı hatası: %1").arg(err));
        if (active_transport_ == tcp_transport_ && !tcp_transport_->isOpen()) {
            const bool should_retry = user_requested_connect_ && was_ever_connected_;
            closeActiveTransport();
            if (should_retry && reconnect_timer_ != nullptr) {
                user_requested_connect_ = true;
                reconnect_timer_->start();
                statusBar()->showMessage(
                    QStringLiteral("Bağlantı koptu (%1) — 2.5 sn içinde otomatik yeniden bağlanılıyor...")
                        .arg(err));
            }
        }
    };
    connect(udp_transport_, &IMavlinkTransport::errorOccurred, this, onTransportError);
    connect(serial_transport_, &IMavlinkTransport::errorOccurred, this, onTransportError);
    connect(tcp_transport_, &IMavlinkTransport::errorOccurred, this, onTransportError);

    connect(session_, &MavlinkSession::vehicleStateChanged, this,
            [this](const VehicleState& state) {
                if (isFiniteNonZeroCoordinate(state.position)) {
                    last_valid_uav_pos_ = state.position;
                    has_valid_uav_pos_ = true;
                }
                pfd_hud_->setLinkState(session_->linkState());
                pfd_hud_->setVehicleState(state);
                telemetry_panel_->updateState(state, session_->linkState());
                map_widget_->updateVehicle(state);
                mavlink_console_->updateMessageRates(state.msg_rates_hz);
                if (failsafe_monitor_ != nullptr) {
                    failsafe_monitor_->evaluateState(state, session_->linkState());
                }
            });

    connect(session_, &MavlinkSession::linkStateChanged, this,
            [this](LinkState state) {
                pfd_hud_->setLinkState(state);
                telemetry_panel_->updateState(session_->vehicleState(), state);
                updateLinkBadge(state);
                if (failsafe_monitor_ != nullptr) {
                    failsafe_monitor_->evaluateState(session_->vehicleState(), state);
                }

                if (state == LinkState::Connected) {
                    was_ever_connected_ = true;
                    if (reconnect_timer_ != nullptr) {
                        reconnect_timer_->stop();
                    }
                    if (session_db_ != nullptr && session_db_->isOpen() &&
                        session_db_->activeSessionId() <= 0) {
                        const QString desc = active_transport_ != nullptr
                                                 ? active_transport_->description()
                                                 : QStringLiteral("MAVLink");
                        session_db_->startSession(desc);
                    }
                    statusBar()->showMessage(
                        QStringLiteral("Araç bağlandı (SysID %1)")
                            .arg(session_->targetSystemId()));
                } else if (state == LinkState::LinkLost) {
                    statusBar()->showMessage(
                        QStringLiteral("UYARI: MAVLink bağlantısı koptu — otomatik bekleniyor/yeniden bağlanılıyor!"));
                } else if (state == LinkState::Disconnected) {
                    if (active_transport_ != nullptr && !active_transport_->isOpen()) {
                        const bool should_retry = user_requested_connect_ && was_ever_connected_;
                        active_transport_ = nullptr;
                        connect_button_->setText(QStringLiteral("Bağlan"));
                        if (should_retry && reconnect_timer_ != nullptr) {
                            reconnect_timer_->start();
                        }
                    }
                    if (session_db_ != nullptr && session_db_->activeSessionId() > 0) {
                        session_db_->endSession();
                    }
                }
            });

    connect(session_, &MavlinkSession::telemetrySampleReady, this,
            [this](const VehicleState& state) {
                if (session_db_ != nullptr && session_db_->isOpen() &&
                    session_db_->activeSessionId() > 0) {
                    session_db_->enqueueTelemetry(QDateTime::currentMSecsSinceEpoch(), state);
                }
            });

    connect(session_, &MavlinkSession::statusTextReceived, this,
            [this](const StatusLogEntry& entry) {
                mavlink_console_->appendStatusText(entry);
                if (failsafe_monitor_ != nullptr) {
                    failsafe_monitor_->ingestStatusText(entry);
                }
                if (session_db_ != nullptr && session_db_->isOpen() &&
                    session_db_->activeSessionId() > 0) {
                    session_db_->logStatusText(entry);
                }
            });

    connect(session_, &MavlinkSession::commandAckReceived, this,
            [this](quint16 cmd_id, quint8 result) {
                statusBar()->showMessage(
                    QStringLiteral("Komut %1 yanıtı: MAV_RESULT=%2").arg(cmd_id).arg(result),
                    4000);
            });

    // TelemetryPanel -> MavlinkSession commands
    connect(telemetry_panel_, &TelemetryPanel::flightModeRequested,
            session_, &MavlinkSession::requestFlightMode);
    connect(telemetry_panel_, &TelemetryPanel::armDisarmRequested,
            session_, &MavlinkSession::requestArmDisarm);
    connect(telemetry_panel_, &TelemetryPanel::setHomeRequested,
            session_, &MavlinkSession::requestSetHomeCurrent);
    connect(telemetry_panel_, &TelemetryPanel::rtlRequested, this, [this]() {
        session_->requestFlightMode(ArduCopterMode::Rtl);
    });
    connect(telemetry_panel_, &TelemetryPanel::landRequested, this, [this]() {
        session_->requestFlightMode(ArduCopterMode::Land);
    });

    // Map <-> Mission & Geofence
    connect(mission_panel_, &MissionPanel::waypointEditModeToggled,
            map_widget_, &OfflineMapWidget::setWaypointEditMode);
    connect(map_widget_, &OfflineMapWidget::waypointClicked,
            mission_panel_, &MissionPanel::appendWaypoint);
    connect(mission_panel_, &MissionPanel::missionItemsUpdated,
            map_widget_, &OfflineMapWidget::setMissionItems);
    connect(map_widget_, &OfflineMapWidget::guidedTargetRequested,
            this, &MainWindow::handleGuidedGoToRequest);

    connect(param_mgr_, &ParameterManager::parametersSynced,
            mission_panel_, &MissionPanel::syncGeofenceFromParameters);
    connect(mission_panel_, &MissionPanel::geofenceChanged, this,
            [this](const GeofenceConfig& cfg) {
                map_widget_->setGeofence(resolveGeofenceHome(), cfg);
            });

    // SAR overlay <-> panel <-> popup <-> store <-> bridge wiring
    connect(sar_overlay_, &DetectionPinOverlay::targetClicked, this,
            [this](std::uint32_t target_id) {
                if (sar_panel_ != nullptr) {
                    sar_panel_->selectTarget(target_id);
                }
                openSarTargetPopup(target_id);
            });
    connect(sar_panel_, &SarPanel::openTargetPopupRequested, this,
            [this](std::uint32_t target_id) {
                if (sar_overlay_ != nullptr) {
                    sar_overlay_->setSelectedTargetId(target_id);
                }
                openSarTargetPopup(target_id);
            });
    connect(sar_panel_, &SarPanel::focusTargetRequested, this,
            [this](std::uint32_t target_id) {
                if (sar_overlay_ != nullptr) {
                    sar_overlay_->setSelectedTargetId(target_id);
                }
                if (sar_store_ == nullptr || map_widget_ == nullptr) {
                    return;
                }
                if (const auto target = sar_store_->targetById(target_id)) {
                    if (std::isfinite(target->lat_deg) && std::isfinite(target->lon_deg)) {
                        map_widget_->setCenter(sar::geo::GeoPoint{target->lat_deg, target->lon_deg});
                    }
                }
            });
    connect(sar_panel_, &SarPanel::targetSelected, this,
            [this](std::uint32_t target_id) {
                if (sar_overlay_ != nullptr) {
                    sar_overlay_->setSelectedTargetId(target_id);
                }
            });
    connect(sar_panel_, &SarPanel::hideFalsePositivesToggled,
            sar_overlay_, &DetectionPinOverlay::setHideFalsePositives);
    connect(sar_panel_, &SarPanel::showGroundTruthErrorsToggled,
            sar_overlay_, &DetectionPinOverlay::setShowGroundTruthErrors);
    connect(sar_panel_, &SarPanel::gtPickModeRequested,
            sar_overlay_, &DetectionPinOverlay::setGtPickMode);
    connect(sar_overlay_, &DetectionPinOverlay::gtLocationPicked, this,
            [this](double lat_deg, double lon_deg) {
                if (sar_panel_ != nullptr) {
                    sar_panel_->setPickedGroundTruthLocation(lat_deg, lon_deg);
                }
                statusBar()->showMessage(
                    QStringLiteral("GT konumu haritadan seçildi: %1, %2")
                        .arg(lat_deg, 0, 'f', 6)
                        .arg(lon_deg, 0, 'f', 6),
                    4000);
            });
    connect(sar_overlay_, &DetectionPinOverlay::gtPickModeChanged,
            sar_panel_, &SarPanel::setGtPickActive);

    connect(sar_store_, &SarDetectionStore::targetAdded, this,
            [this](const SarTarget& target) {
                if (vlm_supervisor_ != nullptr && vlm_supervisor_->isReady()) {
                    const auto dets = sar_store_->detectionsForTarget(target.target_id);
                    if (!dets.isEmpty()) {
                        enqueueVlmForDetection(target.target_id, dets.last().event_uuid);
                    }
                }
            });

    connect(vlm_supervisor_, &VlmSupervisor::stateChanged, this,
            [this](VlmServerState state, const QString& detail) {
                const bool ready = (state == VlmServerState::Ready);
                if (vlm_worker_ != nullptr) {
                    vlm_worker_->setEndpoint(vlm_supervisor_->chatCompletionsUrl());
                    vlm_worker_->setEnabled(ready);
                }
                if (!pin_popup_.isNull()) {
                    pin_popup_->setVlmAvailable(ready);
                }
                updateVlmToggleUi(state);
                if (!detail.isEmpty()) {
                    statusBar()->showMessage(QStringLiteral("VLM: %1").arg(detail), 5000);
                }
            });

    connect(vlm_worker_, &VlmWorker::jobStarted, this,
            [this](std::uint32_t target_id, const QString&) {
                if (sar_store_ != nullptr) {
                    (void)sar_store_->updateTargetVlmResult(target_id, VlmStatus::Running);
                }
            });

    connect(vlm_worker_, &VlmWorker::jobFinished, this,
            [this](const VlmJobResult& res) {
                if (sar_store_ == nullptr) {
                    return;
                }
                if (res.success) {
                    (void)sar_store_->updateTargetVlmResult(
                        res.target_id, VlmStatus::Completed, res.assessment);
                    statusBar()->showMessage(
                        QStringLiteral("Hedef #%1 Gemma 4 analizi tamamlandı (%2 ms)")
                            .arg(res.target_id)
                            .arg(res.latency_ms),
                        5000);
                } else {
                    (void)sar_store_->updateTargetVlmResult(res.target_id, VlmStatus::Failed);
                    statusBar()->showMessage(
                        QStringLiteral("Hedef #%1 VLM başarısız (B Planı): %2")
                            .arg(res.target_id)
                            .arg(res.error_message),
                        5000);
                }
            });

    connect(sar_store_, &SarDetectionStore::targetUpdated, this,
            [this](const SarTarget& target) {
                if (!pin_popup_.isNull() && pin_popup_->isVisible() &&
                    pin_popup_->targetId() == target.target_id) {
                    pin_popup_->setTarget(
                        target, sar_store_->detectionsForTarget(target.target_id));
                }
            });
    connect(sar_bridge_, &SarBridgeServer::detectionIngested, this,
            [this](const QString&, const SarIngestionResult& result) {
                if (result.ack.status == sar::msg::DetectionAckStatus::Accepted) {
                    statusBar()->showMessage(
                        QStringLiteral("Yeni SAR tespit pini (#%1) eklendi").arg(result.target_id),
                        4000);
                }
            });
}

void MainWindow::refreshSerialPorts() {
    const QString previous_port = serial_port_combo_->currentData().toString();
    const QList<SerialPortInfo> ports = SerialTransport::availablePorts();

    serial_port_combo_->clear();
    if (ports.isEmpty()) {
        serial_port_combo_->addItem(QStringLiteral("Port bulunamadı"), QString());
        serial_port_combo_->setEnabled(false);
        return;
    }

    serial_port_combo_->setEnabled(true);
    int matched_idx = 0;
    for (int i = 0; i < ports.size(); ++i) {
        const SerialPortInfo& info = ports[i];
        const QString label = info.description.isEmpty()
                                  ? info.port_name
                                  : QStringLiteral("%1 - %2").arg(info.port_name, info.description);
        serial_port_combo_->addItem(label, info.port_name);
        if (!previous_port.isEmpty() && info.port_name == previous_port) {
            matched_idx = i;
        }
    }
    serial_port_combo_->setCurrentIndex(matched_idx);
}

void MainWindow::toggleConnection() {
    if (active_transport_ != nullptr) {
        user_requested_connect_ = false;
        was_ever_connected_ = false;
        if (reconnect_timer_ != nullptr) {
            reconnect_timer_->stop();
        }
        closeActiveTransport();
        statusBar()->showMessage(QStringLiteral("Bağlantı kesildi."));
        return;
    }

    user_requested_connect_ = true;
    was_ever_connected_ = false;
    attemptReconnect();
}

void MainWindow::attemptReconnect() {
    if (!user_requested_connect_ || active_transport_ != nullptr) {
        return;
    }

    const auto type = static_cast<TransportType>(transport_combo_->currentData().toInt());
    TransportConfig cfg;
    cfg.type = type;

    IMavlinkTransport* chosen = nullptr;
    switch (type) {
        case TransportType::Udp:
            cfg.host = udp_host_edit_->text().trimmed();
            cfg.local_port = static_cast<quint16>(udp_port_spin_->value());
            cfg.remote_port = static_cast<quint16>(udp_port_spin_->value());
            chosen = udp_transport_;
            break;
        case TransportType::Serial: {
            const QString port_name = serial_port_combo_->currentData().toString().trimmed();
            if (port_name.isEmpty()) {
                statusBar()->showMessage(QStringLiteral("Bağlanılacak seri port bulunamadı."));
                user_requested_connect_ = false;
                return;
            }
            cfg.serial_port_name = port_name;
            cfg.baud_rate = baud_combo_->currentData().toInt();
            chosen = serial_transport_;
            break;
        }
        case TransportType::Tcp:
            cfg.host = tcp_host_edit_->text().trimmed();
            cfg.remote_port = static_cast<quint16>(tcp_port_spin_->value());
            chosen = tcp_transport_;
            break;
    }

    if (chosen == nullptr) {
        return;
    }

    active_transport_ = chosen;
    session_->attachTransport(chosen);

    if (!chosen->open(cfg)) {
        session_->attachTransport(nullptr);
        active_transport_ = nullptr;
        connect_button_->setText(QStringLiteral("Bağlan"));
        updateLinkBadge(LinkState::Disconnected);
        if (was_ever_connected_ && user_requested_connect_ && reconnect_timer_ != nullptr) {
            reconnect_timer_->start();
        } else {
            user_requested_connect_ = false;
        }
        return;
    }

    connect_button_->setText(QStringLiteral("Kes"));
    if (type == TransportType::Tcp && !chosen->isOpen()) {
        updateLinkBadge(LinkState::Connecting);
        pfd_hud_->setLinkState(LinkState::Connecting);
        telemetry_panel_->updateState(session_->vehicleState(), LinkState::Connecting);
    }
    statusBar()->showMessage(QStringLiteral("Bağlanılıyor..."));
}

void MainWindow::closeActiveTransport() {
    IMavlinkTransport* prev = active_transport_;
    active_transport_ = nullptr;

    if (prev != nullptr) {
        prev->close();
    }
    if (session_ != nullptr) {
        session_->attachTransport(nullptr);
    }
    if (session_db_ != nullptr && session_db_->activeSessionId() > 0) {
        session_db_->endSession();
    }

    connect_button_->setText(QStringLiteral("Bağlan"));
    updateLinkBadge(LinkState::Disconnected);
    if (pfd_hud_ != nullptr) {
        pfd_hud_->setLinkState(LinkState::Disconnected);
    }
}

void MainWindow::updateLinkBadge(LinkState state) {
    setBadgeVisual(link_badge_, linkStateToString(state), badgeRoleForLinkState(state));
}

void MainWindow::handleGuidedGoToRequest(double lat, double lon) {
    const double default_alt =
        (std::isfinite(session_->vehicleState().rel_alt_m) &&
         session_->vehicleState().rel_alt_m >= 5.0)
            ? session_->vehicleState().rel_alt_m
            : 25.0;

    bool alt_ok = false;
    const double target_alt = QInputDialog::getDouble(
        this,
        QStringLiteral("GUIDED Hedef İrtifası"),
        QStringLiteral("Hedef (%1, %2) için bağıl irtifa (m AGL):")
            .arg(lat, 0, 'f', 6)
            .arg(lon, 0, 'f', 6),
        default_alt,
        2.0,
        500.0,
        1,
        &alt_ok);
    if (!alt_ok) {
        return;
    }

    const QString confirm_body = QStringLiteral(
        "İHA (%1, %2) koordinatına %3 m AGL irtifada GUIDED yönlendirilecek.\n"
        "Hava sahasının güvenli olduğunu onaylıyor musunuz?")
                                     .arg(lat, 0, 'f', 6)
                                     .arg(lon, 0, 'f', 6)
                                     .arg(target_alt, 0, 'f', 1);

    if (QMessageBox::question(
            this,
            QStringLiteral("GUIDED Hedef Onayı"),
            confirm_body,
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No) != QMessageBox::Yes) {
        return;
    }

    session_->requestGuidedGoTo(lat, lon, static_cast<float>(target_alt));
    statusBar()->showMessage(
        QStringLiteral("GUIDED hedef gönderildi: %1, %2 @ %3 m")
            .arg(lat, 0, 'f', 6)
            .arg(lon, 0, 'f', 6)
            .arg(target_alt, 0, 'f', 1));
}

void MainWindow::handlePrefetchRequest() {
    if (tile_cache_ == nullptr || map_widget_ == nullptr) {
        return;
    }
    const MapBounds bounds = map_widget_->visibleBounds();
    TilePrefetchDialog dialog(tile_cache_,
                              map_widget_->provider(),
                              bounds.min_lat,
                              bounds.min_lon,
                              bounds.max_lat,
                              bounds.max_lon,
                              map_widget_->zoom(),
                              this);
    dialog.exec();
}

void MainWindow::handleExportCsvRequest() {
    if (session_db_ == nullptr || !session_db_->isOpen()) {
        return;
    }

    qint64 target_id = session_db_->activeSessionId();
    if (target_id <= 0) {
        const QList<qint64> ids = session_db_->sessionIds();
        if (!ids.isEmpty()) {
            target_id = ids.back();
        }
    }
    if (target_id <= 0) {
        QMessageBox::information(
            this,
            QStringLiteral("Oturum Bulunamadı"),
            QStringLiteral("Dışa aktarılacak kayıtlı telemetri oturumu henüz yok."));
        return;
    }

    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Uçuş Telemetrisi CSV Dışa Aktar"),
        QStringLiteral("sar_session_%1.csv").arg(target_id),
        QStringLiteral("CSV Dosyaları (*.csv);;Tüm Dosyalar (*)"));
    if (path.isEmpty()) {
        return;
    }

    QString err;
    if (!session_db_->exportSessionCsv(target_id, path, &err)) {
        QMessageBox::warning(this, QStringLiteral("CSV Dışa Aktarma Hatası"), err);
        return;
    }

    statusBar()->showMessage(
        QStringLiteral("Oturum #%1 CSV dosyasına aktarıldı: %2").arg(target_id).arg(path));
}

void MainWindow::handleVlmToggleClicked(bool checked) {
    if (vlm_supervisor_ == nullptr) {
        return;
    }
    if (checked) {
        const VlmConfig vlm_cfg = discoverVlmConfig({
            QCoreApplication::applicationDirPath(),
            QDir::currentPath(),
            QDir(data_dir_).absolutePath(),
        });
        vlm_supervisor_->setConfig(vlm_cfg);
        if (vlm_worker_ != nullptr) {
            vlm_worker_->setEndpoint(vlm_supervisor_->chatCompletionsUrl());
            vlm_worker_->setTimeoutMs(vlm_cfg.request_timeout_ms);
            vlm_worker_->setRoiSettings(vlm_cfg.roi_max_dim_px, vlm_cfg.roi_margin_ratio);
        }
        vlm_supervisor_->start();
        updateVlmToggleUi(vlm_supervisor_->state());
    } else {
        if (vlm_worker_ != nullptr) {
            vlm_worker_->setEnabled(false);
        }
        vlm_supervisor_->stop();
        updateVlmToggleUi(vlm_supervisor_->state());
    }
}

void MainWindow::updateVlmToggleUi(VlmServerState state) {
    if (vlm_toggle_button_ == nullptr) {
        return;
    }
    const QSignalBlocker blocker(vlm_toggle_button_);
    switch (state) {
    case VlmServerState::Starting:
        vlm_toggle_button_->setChecked(true);
        vlm_toggle_button_->setText(QStringLiteral("VLM: Başlatılıyor..."));
        break;
    case VlmServerState::Ready:
        vlm_toggle_button_->setChecked(true);
        vlm_toggle_button_->setText(QStringLiteral("VLM: Aktif"));
        break;
    case VlmServerState::Stopped:
    case VlmServerState::Unavailable:
    case VlmServerState::Error:
        vlm_toggle_button_->setChecked(false);
        vlm_toggle_button_->setText(QStringLiteral("VLM: Kapalı"));
        break;
    }
}

void MainWindow::openSarTargetPopup(std::uint32_t target_id) {
    if (sar_store_ == nullptr || !sar_store_->isOpen()) {
        return;
    }

    const auto target = sar_store_->targetById(target_id);
    if (!target.has_value()) {
        return;
    }

    if (pin_popup_.isNull()) {
        pin_popup_ = new PinPopupDialog(this);
        connect(pin_popup_, &PinPopupDialog::operatorStatusSubmitted, this,
                [this](std::uint32_t id, OperatorStatus status, const QString& note) {
                    if (sar_store_ == nullptr) {
                        return;
                    }
                    if (sar_store_->updateOperatorStatus(id, status, note)) {
                        statusBar()->showMessage(
                            QStringLiteral("Hedef #%1 operatör durumu güncellendi (%2)")
                                .arg(id)
                                .arg(operatorStatusToString(status)),
                            4000);
                    }
                });
        connect(pin_popup_, &PinPopupDialog::focusMapRequested, this,
                [this](double lat_deg, double lon_deg) {
                    if (map_widget_ != nullptr && std::isfinite(lat_deg) && std::isfinite(lon_deg)) {
                        map_widget_->setCenter(sar::geo::GeoPoint{lat_deg, lon_deg});
                    }
                });
        connect(pin_popup_, &PinPopupDialog::vlmAnalysisRequested, this,
                [this](const QString& uuid) {
                    if (sar_store_ == nullptr) {
                        return;
                    }
                    if (const auto det = sar_store_->detectionByUuid(uuid)) {
                        enqueueVlmForDetection(det->target_id, det->event_uuid);
                    }
                });
        connect(pin_popup_, &PinPopupDialog::triageOverrideSubmitted, this,
                [this](std::uint32_t id, const QString& triage_code) {
                    if (sar_store_ == nullptr) {
                        return;
                    }
                    const auto existing = sar_store_->targetById(id);
                    if (!existing.has_value()) {
                        return;
                    }
                    sar::msg::VlmAssessment updated = existing->vlm_assessment;
                    updated.triyaj = triage_code.toStdString();
                    updated.tibbi_tani_degildir = true;
                    if (sar_store_->updateTargetVlmResult(id, VlmStatus::Completed, updated)) {
                        statusBar()->showMessage(
                            QStringLiteral("Hedef #%1 triyaj güncellendi: %2")
                                .arg(id)
                                .arg(triage_code.toUpper()),
                            4000);
                    }
                });
    }

    pin_popup_->setTarget(*target, sar_store_->detectionsForTarget(target_id));
    pin_popup_->setVlmAvailable(vlm_supervisor_ != nullptr && vlm_supervisor_->isReady());
    pin_popup_->show();
    pin_popup_->raise();
    pin_popup_->activateWindow();
}

void MainWindow::enqueueVlmForDetection(std::uint32_t target_id, const QString& event_uuid) {
    if (sar_store_ == nullptr || vlm_worker_ == nullptr) {
        return;
    }
    const auto det = sar_store_->detectionByUuid(event_uuid);
    if (!det.has_value()) {
        return;
    }
    QFile img_file(det->image_path);
    if (!img_file.open(QIODevice::ReadOnly)) {
        statusBar()->showMessage(
            QStringLiteral("Hedef #%1 JPEG dosyası okunamadı (%2)").arg(target_id).arg(det->image_path),
            4000);
        return;
    }
    (void)sar_store_->updateTargetVlmResult(target_id, VlmStatus::Queued);
    VlmRequest req;
    req.target_id = target_id;
    req.event_uuid = event_uuid;
    req.full_jpeg_bytes = img_file.readAll();
    req.bbox_norm = det->bbox_norm;
    vlm_worker_->enqueue(req);
}

sar::geo::GeoPoint MainWindow::resolveGeofenceHome() const noexcept {
    if (has_valid_uav_pos_) {
        return last_valid_uav_pos_;
    }
    return sar::geo::GeoPoint{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon};
}

bool MainWindow::canPersistSettings() const {
    return !QCoreApplication::organizationName().isEmpty() &&
           !QCoreApplication::applicationName().isEmpty();
}

void MainWindow::loadSettings() {
    if (!canPersistSettings()) {
        return;
    }

    QSettings settings;
    if (settings.value(QStringLiteral("window/layoutVersion"), 0).toInt() == 3) {
        const QByteArray geometry = settings.value(QStringLiteral("window/geometry")).toByteArray();
        if (!geometry.isEmpty()) {
            restoreGeometry(geometry);
        }
        const QByteArray win_state = settings.value(QStringLiteral("window/state")).toByteArray();
        if (!win_state.isEmpty()) {
            restoreState(win_state);
        }
    }

    const int transport_idx = settings.value(QStringLiteral("transport/index"), 0).toInt();
    if (transport_idx >= 0 && transport_idx < transport_combo_->count()) {
        transport_combo_->setCurrentIndex(transport_idx);
    }

    const QString udp_host = settings.value(QStringLiteral("transport/udp_host")).toString();
    if (!udp_host.isEmpty()) {
        udp_host_edit_->setText(udp_host);
    }
    const int udp_port = settings.value(QStringLiteral("transport/udp_port"), 14550).toInt();
    udp_port_spin_->setValue(std::clamp(udp_port, 1, 65535));

    const qint32 baud = settings.value(QStringLiteral("transport/baud"), 115200).toInt();
    const int baud_idx = baud_combo_->findData(baud);
    if (baud_idx >= 0) {
        baud_combo_->setCurrentIndex(baud_idx);
    }

    const QString serial_port = settings.value(QStringLiteral("transport/serial_port")).toString();
    if (!serial_port.isEmpty()) {
        const int port_idx = serial_port_combo_->findData(serial_port);
        if (port_idx >= 0) {
            serial_port_combo_->setCurrentIndex(port_idx);
        }
    }

    const QString tcp_host = settings.value(QStringLiteral("transport/tcp_host")).toString();
    if (!tcp_host.isEmpty()) {
        tcp_host_edit_->setText(tcp_host);
    }
    const int tcp_port = settings.value(QStringLiteral("transport/tcp_port"), 5760).toInt();
    tcp_port_spin_->setValue(std::clamp(tcp_port, 1, 65535));

    const bool strict_offline = settings.value(QStringLiteral("map/strict_offline"), false).toBool();
    offline_mode_button_->setChecked(strict_offline);
}

void MainWindow::saveSettings() {
    if (!canPersistSettings() || settings_saved_) {
        return;
    }
    settings_saved_ = true;

    QSettings settings;
    settings.setValue(QStringLiteral("window/layoutVersion"), 3);
    settings.setValue(QStringLiteral("window/geometry"), saveGeometry());
    settings.setValue(QStringLiteral("window/state"), saveState());
    settings.setValue(QStringLiteral("transport/index"), transport_combo_->currentIndex());
    settings.setValue(QStringLiteral("transport/udp_host"), udp_host_edit_->text().trimmed());
    settings.setValue(QStringLiteral("transport/udp_port"), udp_port_spin_->value());
    settings.setValue(QStringLiteral("transport/serial_port"), serial_port_combo_->currentData().toString());
    settings.setValue(QStringLiteral("transport/baud"), baud_combo_->currentData().toInt());
    settings.setValue(QStringLiteral("transport/tcp_host"), tcp_host_edit_->text().trimmed());
    settings.setValue(QStringLiteral("transport/tcp_port"), tcp_port_spin_->value());
    settings.setValue(QStringLiteral("map/strict_offline"), offline_mode_button_->isChecked());
}

void MainWindow::shutdownCleanly() {
    if (shutdown_done_) {
        return;
    }
    shutdown_done_ = true;

    saveSettings();
    user_requested_connect_ = false;
    if (reconnect_timer_ != nullptr) {
        reconnect_timer_->stop();
    }
    if (live_camera_widget_ != nullptr) {
        live_camera_widget_->stopStream();
    }
    closeActiveTransport();

    if (!pin_popup_.isNull()) {
        pin_popup_->close();
    }
    if (map_widget_ != nullptr && sar_overlay_ != nullptr) {
        map_widget_->removeOverlay(sar_overlay_);
    }
    if (vlm_worker_ != nullptr) {
        vlm_worker_->cancelAll();
    }
    if (vlm_supervisor_ != nullptr) {
        vlm_supervisor_->stop();
    }
    if (sar_bridge_ != nullptr) {
        sar_bridge_->stop();
    }
    if (sar_store_ != nullptr) {
        sar_store_->close();
    }
    if (session_db_ != nullptr) {
        session_db_->endSession();
        session_db_->close();
    }
    if (tile_cache_ != nullptr) {
        tile_cache_->cancelPrefetch();
        tile_cache_->close();
    }
}

} // namespace sar::gcs
