#pragma once

#include <cstdint>
#include <optional>

#include <QPointer>
#include <QString>
#include <QWidget>

#include "core/sar/sar_types.hpp"
#include "sar_protocol/types.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QJsonObject;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTabWidget;
class QTableWidget;

namespace sar::gcs {

class SarBridgeServer;
class SarDetectionStore;

/// 3-tab monochrome right dock panel for SAR detections, Pi 5 health/vision control
/// (including 2-axis camera mount/gimbal commands), and field GT/KPI evaluation.
class SarPanel final : public QWidget {
    Q_OBJECT

public:
    explicit SarPanel(SarDetectionStore* store,
                      SarBridgeServer* bridge = nullptr,
                      QWidget* parent = nullptr);

    void refreshAll();
    void selectTarget(std::uint32_t target_id);
    void setPickedGroundTruthLocation(double lat_deg, double lon_deg);
    void setGtPickActive(bool active);
    void syncServerStatus(bool listening,
                          quint16 port,
                          const QString& status_text,
                          const char* badge_role);

    [[nodiscard]] bool exportCsvToDirectory(const QString& dir_path,
                                            QString* error_out = nullptr);

signals:
    void openTargetPopupRequested(std::uint32_t target_id);
    void focusTargetRequested(std::uint32_t target_id);
    void targetSelected(std::uint32_t target_id);
    void hideFalsePositivesToggled(bool hide);
    void showGroundTruthErrorsToggled(bool show);
    void gtPickModeRequested(bool enabled);
    void serverStateChanged(bool listening, quint16 port);

private:
    [[nodiscard]] QWidget* buildTargetsTab();
    [[nodiscard]] QWidget* buildPiHealthControlTab();
    [[nodiscard]] QWidget* buildExperimentGtTab();

    void connectStoreSignals();
    void connectBridgeSignals();

    void refreshTargetsTable();
    void refreshServerStatus();
    void refreshPiHealthFromStore();
    void updatePiHealthDisplay(const sar::msg::PiHealth& health);
    void refreshGroundTruthTable();
    void refreshKpiSummary();
    void updateTargetActionButtons();

    [[nodiscard]] std::optional<std::uint32_t> selectedTargetIdFromTable() const;
    [[nodiscard]] std::optional<qint64> selectedGroundTruthIdFromTable() const;

    void sendVisionCommand(sar::msg::VisionCmdAction action, const QJsonObject& params);
    void toggleServerListening();
    void addGroundTruthFromForm();
    void removeSelectedGroundTruth();
    void handleExportCsvClicked();

    QPointer<SarDetectionStore> store_;
    QPointer<SarBridgeServer> bridge_;

    std::optional<std::uint32_t> selected_target_id_;
    bool suppress_target_selected_signal_{false};

    QTabWidget* tabs_{nullptr};

    // Tab 0: Tespitler
    QComboBox* filter_combo_{nullptr};
    QCheckBox* hide_false_positives_check_{nullptr};
    QTableWidget* targets_table_{nullptr};
    QPushButton* open_popup_button_{nullptr};
    QPushButton* focus_target_button_{nullptr};

    // Tab 1: Pi 5 Sağlık & Kontrol
    QSpinBox* server_port_spin_{nullptr};
    QPushButton* server_toggle_button_{nullptr};
    QLabel* server_status_badge_{nullptr};
    QLabel* peer_label_{nullptr};

    QLabel* health_fps_value_{nullptr};
    QLabel* health_cpu_temp_value_{nullptr};
    QLabel* health_cpu_load_value_{nullptr};
    QLabel* health_mem_value_{nullptr};
    QLabel* health_unsynced_value_{nullptr};
    QLabel* health_rssi_value_{nullptr};
    QLabel* health_camera_badge_{nullptr};
    QLabel* health_mavlink_badge_{nullptr};
    QLabel* health_model_value_{nullptr};

    QPushButton* pause_vision_button_{nullptr};
    QPushButton* resume_vision_button_{nullptr};
    QPushButton* capture_now_button_{nullptr};
    QComboBox* model_combo_{nullptr};
    QPushButton* apply_model_button_{nullptr};
    QDoubleSpinBox* dedup_radius_spin_{nullptr};
    QPushButton* apply_dedup_button_{nullptr};
    QComboBox* geo_mode_combo_{nullptr};
    QPushButton* apply_geo_mode_button_{nullptr};

    QDoubleSpinBox* mount_pitch_spin_{nullptr};
    QDoubleSpinBox* mount_roll_spin_{nullptr};
    QDoubleSpinBox* mount_yaw_spin_{nullptr};
    QComboBox* mount_frame_combo_{nullptr};
    QPushButton* apply_mount_button_{nullptr};
    QLabel* vision_cmd_feedback_label_{nullptr};

    // Tab 2: Deney & GT
    QLineEdit* gt_label_edit_{nullptr};
    QDoubleSpinBox* gt_lat_spin_{nullptr};
    QDoubleSpinBox* gt_lon_spin_{nullptr};
    QPushButton* gt_pick_map_button_{nullptr};
    QPushButton* gt_add_button_{nullptr};
    QPushButton* gt_remove_button_{nullptr};
    QCheckBox* show_gt_errors_check_{nullptr};
    QTableWidget* gt_table_{nullptr};

    QLabel* kpi_detections_value_{nullptr};
    QLabel* kpi_targets_value_{nullptr};
    QLabel* kpi_dup_ratio_value_{nullptr};
    QLabel* kpi_latency_value_{nullptr};
    QLabel* kpi_fps_value_{nullptr};
    QLabel* kpi_pos_error_value_{nullptr};
    QPushButton* export_sar_csv_button_{nullptr};
};

} // namespace sar::gcs
