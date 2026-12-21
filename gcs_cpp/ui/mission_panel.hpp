#pragma once

#include <QList>
#include <QPointer>
#include <QWidget>

#include "core/mavlink/mission_manager.hpp"
#include "core/mavlink/parameter_manager.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QProgressBar;
class QPushButton;
class QTableWidget;
class QTableWidgetItem;

namespace sar::gcs {

/// Operational dock widget for editing ArduCopter waypoint missions and
/// configuring Geofence parameters / map preview.
class MissionPanel final : public QWidget {
    Q_OBJECT

public:
    explicit MissionPanel(MissionManager* mission_mgr,
                          ParameterManager* param_mgr = nullptr,
                          QWidget* parent = nullptr);

    void appendWaypoint(double lat, double lon);
    void setItems(const QList<MissionItem>& items);
    [[nodiscard]] QList<MissionItem> items() const;
    void syncGeofenceFromParameters(const QList<ParamEntry>& params);
    void setDefaultCenter(double lat_deg, double lon_deg) noexcept;

signals:
    void waypointEditModeToggled(bool enabled);
    void missionItemsUpdated(const QList<MissionItem>& items);
    void geofenceChanged(const GeofenceConfig& config);

private:
    void insertRowForItem(int row, const MissionItem& item);
    void renumberRows();
    void updateEmptyStatus();
    void updateValidationBanner();
    void handleGeneratePattern();
    void handleSaveWpl();
    void handleLoadWpl();
    void handleCellChanged(QTableWidgetItem* item);
    [[nodiscard]] GeofenceConfig currentGeofenceConfig() const;

    QPointer<MissionManager> mission_mgr_;
    QPointer<ParameterManager> param_mgr_;

    QPushButton* waypoint_edit_toggle_{nullptr};
    QPushButton* delete_selected_button_{nullptr};
    QPushButton* clear_table_button_{nullptr};
    QPushButton* upload_button_{nullptr};
    QPushButton* download_button_{nullptr};
    QPushButton* clear_vehicle_button_{nullptr};

    QComboBox* pattern_combo_{nullptr};
    QDoubleSpinBox* pattern_size_spin_{nullptr};
    QDoubleSpinBox* pattern_spacing_spin_{nullptr};
    QDoubleSpinBox* pattern_alt_spin_{nullptr};
    QDoubleSpinBox* pattern_heading_spin_{nullptr};
    QPushButton* generate_pattern_button_{nullptr};
    QPushButton* save_wpl_button_{nullptr};
    QPushButton* load_wpl_button_{nullptr};

    QTableWidget* table_{nullptr};
    QProgressBar* progress_bar_{nullptr};
    QLabel* status_label_{nullptr};
    QLabel* mission_validation_label_{nullptr};

    QCheckBox* fence_enable_check_{nullptr};
    QDoubleSpinBox* fence_alt_spin_{nullptr};
    QDoubleSpinBox* fence_radius_spin_{nullptr};
    QComboBox* fence_action_combo_{nullptr};
    QPushButton* apply_geofence_button_{nullptr};

    QList<MissionItem> row_metadata_;
    double default_center_lat_{40.905125};
    double default_center_lon_{29.277744};
    int fence_type_{3};
    bool updating_table_{false};
};

} // namespace sar::gcs
