#pragma once

#include <QComboBox>
#include <QLabel>
#include <QVector>
#include <QWidget>

#include "core/mavlink/vehicle_state.hpp"

namespace sar::gcs {

/// Lightweight pure-QPainter rolling telemetry sparkline/plot widget (120 samples).
class TelemetryPlotWidget final : public QWidget {
    Q_OBJECT

public:
    enum class Metric : int {
        AltitudeM = 0,
        GroundSpeedMps = 1,
        BatteryV = 2,
        PacketLossPct = 3,
    };

    explicit TelemetryPlotWidget(QWidget* parent = nullptr);

    void addSample(const VehicleState& state);
    void setMetric(Metric metric);
    void clear();

    [[nodiscard]] int sampleCount() const noexcept;
    [[nodiscard]] Metric currentMetric() const noexcept;

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    struct Sample {
        double alt_m{0.0};
        double speed_mps{0.0};
        double batt_v{0.0};
        double loss_pct{0.0};
    };

    [[nodiscard]] double valueFor(const Sample& s) const noexcept;
    void updateStatsLabel();

    static constexpr int kMaxSamples = 120;
    QComboBox* metric_combo_{nullptr};
    QLabel* stats_label_{nullptr};
    QVector<Sample> samples_;
    Metric metric_{Metric::AltitudeM};
};

} // namespace sar::gcs
