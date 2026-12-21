#pragma once

#include <functional>

#include <QMetaType>
#include <QString>
#include <QWidget>

#include "core/mavlink/vehicle_state.hpp"

class QComboBox;
class QLabel;
class QPushButton;

namespace sar::gcs {

class TelemetryPlotWidget;

class TelemetryPanel final : public QWidget {
    Q_OBJECT
public:
    using ConfirmCallback = std::function<bool(const QString& title, const QString& body)>;

    explicit TelemetryPanel(QWidget* parent = nullptr);

    void updateState(const VehicleState& state, LinkState link_state);
    void setConfirmCallback(ConfirmCallback callback);

signals:
    void flightModeRequested(ArduCopterMode mode);
    void armDisarmRequested(bool arm, bool force);
    void setHomeRequested();
    void rtlRequested();
    void landRequested();

private:
    ConfirmCallback makeDefaultConfirmCallback();
    bool confirmCriticalAction(const QString& title, const QString& body);

    ConfirmCallback confirm_callback_;

    QLabel* link_badge_{nullptr};
    QLabel* armed_badge_{nullptr};
    QLabel* mode_badge_{nullptr};
    QLabel* gps_badge_{nullptr};

    QLabel* altitude_value_{nullptr};
    QLabel* speed_value_{nullptr};
    QLabel* battery_value_{nullptr};
    QLabel* gps_detail_value_{nullptr};
    QLabel* packet_loss_value_{nullptr};

    QComboBox* mode_combo_{nullptr};
    QPushButton* apply_mode_button_{nullptr};
    QPushButton* set_home_button_{nullptr};
    QPushButton* arm_button_{nullptr};
    QPushButton* disarm_button_{nullptr};
    QPushButton* force_arm_button_{nullptr};
    QPushButton* rtl_button_{nullptr};
    QPushButton* land_button_{nullptr};
    TelemetryPlotWidget* plot_widget_{nullptr};
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::ArduCopterMode)
