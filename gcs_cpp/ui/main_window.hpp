#pragma once

#include <cstdint>

#include <QList>
#include <QMainWindow>
#include <QPointer>
#include <QString>

#include "core/mavlink/vehicle_state.hpp"
#include "sar_protocol/types.hpp"
#include "vlm/vlm_types.hpp"

class QCloseEvent;
class QComboBox;
class QDockWidget;
class QLabel;
class QLineEdit;
class QMenu;
class QPushButton;
class QSpinBox;
class QStackedWidget;
class QTimer;

namespace sar::gcs {

class DetectionPinOverlay;
class FailsafeBannerWidget;
class FailsafeMonitor;
class IMavlinkTransport;
class LiveCameraWidget;
class MavlinkConsoleWidget;
class MavlinkSession;
class MissionManager;
class MissionPanel;
class OfflineMapWidget;
class ParameterManager;
class ParameterPanel;
class PfdHudWidget;
class PinPopupDialog;
class SarBridgeServer;
class SarDetectionStore;
class SarPanel;
class SerialTransport;
class SessionDatabase;
class TcpTransport;
class TelemetryPanel;
class TileCache;
class UdpTransport;
class VlmSupervisor;
class VlmWorker;

/// Top-level ArduCopter & SAR Ground Control Station main window.
class MainWindow final : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(const QString& data_dir = QString(), QWidget* parent = nullptr);
    ~MainWindow() override;

    [[nodiscard]] OfflineMapWidget* mapWidget() const noexcept;
    [[nodiscard]] MavlinkSession* mavlinkSession() const noexcept;
    [[nodiscard]] SessionDatabase* sessionDatabase() const noexcept;
    [[nodiscard]] TileCache* tileCache() const noexcept;
    [[nodiscard]] SarDetectionStore* sarDetectionStore() const noexcept;
    [[nodiscard]] SarBridgeServer* sarBridgeServer() const noexcept;
    [[nodiscard]] SarPanel* sarPanel() const noexcept;
    [[nodiscard]] DetectionPinOverlay* detectionOverlay() const noexcept;
    [[nodiscard]] FailsafeMonitor* failsafeMonitor() const noexcept;
    [[nodiscard]] FailsafeBannerWidget* failsafeBanner() const noexcept;
    [[nodiscard]] LiveCameraWidget* liveCameraWidget() const noexcept;
    [[nodiscard]] VlmSupervisor* vlmSupervisor() const noexcept;
    [[nodiscard]] VlmWorker* vlmWorker() const noexcept;

    void addRightDockWidget(const QString& title, QWidget* widget);

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void setupToolbar();
    void setupDocks();
    void connectSignals();
    void refreshSerialPorts();
    void toggleConnection();
    void attemptReconnect();
    void closeActiveTransport();
    void updateLinkBadge(LinkState state);
    void handleGuidedGoToRequest(double lat, double lon);
    void handlePrefetchRequest();
    void handleExportCsvRequest();
    void handleVlmToggleClicked(bool checked);
    void updateVlmToggleUi(VlmServerState state);
    void openSarTargetPopup(std::uint32_t target_id);
    void enqueueVlmForDetection(std::uint32_t target_id, const QString& event_uuid);
    [[nodiscard]] sar::geo::GeoPoint resolveGeofenceHome() const noexcept;
    [[nodiscard]] bool canPersistSettings() const;
    void loadSettings();
    void saveSettings();
    void shutdownCleanly();

    QString data_dir_;

    TileCache* tile_cache_{nullptr};
    SessionDatabase* session_db_{nullptr};
    SarDetectionStore* sar_store_{nullptr};
    SarBridgeServer* sar_bridge_{nullptr};
    FailsafeMonitor* failsafe_monitor_{nullptr};
    VlmSupervisor* vlm_supervisor_{nullptr};
    VlmWorker* vlm_worker_{nullptr};
    MavlinkSession* session_{nullptr};
    ParameterManager* param_mgr_{nullptr};
    MissionManager* mission_mgr_{nullptr};

    UdpTransport* udp_transport_{nullptr};
    SerialTransport* serial_transport_{nullptr};
    TcpTransport* tcp_transport_{nullptr};
    IMavlinkTransport* active_transport_{nullptr};

    OfflineMapWidget* map_widget_{nullptr};
    FailsafeBannerWidget* failsafe_banner_{nullptr};
    LiveCameraWidget* live_camera_widget_{nullptr};
    DetectionPinOverlay* sar_overlay_{nullptr};
    PfdHudWidget* pfd_hud_{nullptr};
    TelemetryPanel* telemetry_panel_{nullptr};
    MissionPanel* mission_panel_{nullptr};
    ParameterPanel* parameter_panel_{nullptr};
    MavlinkConsoleWidget* mavlink_console_{nullptr};
    SarPanel* sar_panel_{nullptr};
    QPointer<PinPopupDialog> pin_popup_;

    QDockWidget* left_dock_{nullptr};
    QDockWidget* bottom_dock_{nullptr};
    QList<QPointer<QDockWidget>> right_docks_;

    QComboBox* transport_combo_{nullptr};
    QStackedWidget* transport_stack_{nullptr};
    QLineEdit* udp_host_edit_{nullptr};
    QSpinBox* udp_port_spin_{nullptr};
    QComboBox* serial_port_combo_{nullptr};
    QPushButton* refresh_ports_button_{nullptr};
    QComboBox* baud_combo_{nullptr};
    QLineEdit* tcp_host_edit_{nullptr};
    QSpinBox* tcp_port_spin_{nullptr};
    QPushButton* connect_button_{nullptr};
    QLabel* link_badge_{nullptr};
    QPushButton* offline_mode_button_{nullptr};
    QPushButton* prefetch_button_{nullptr};
    QPushButton* export_csv_button_{nullptr};
    QPushButton* vlm_toggle_button_{nullptr};
    QPushButton* panels_button_{nullptr};
    QMenu* panels_menu_{nullptr};

    sar::geo::GeoPoint last_valid_uav_pos_{};
    bool has_valid_uav_pos_{false};
    bool settings_saved_{false};
    bool shutdown_done_{false};
    bool user_requested_connect_{false};
    bool was_ever_connected_{false};
    QTimer* reconnect_timer_{nullptr};
};

} // namespace sar::gcs
