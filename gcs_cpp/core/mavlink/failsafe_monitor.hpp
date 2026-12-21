#pragma once

#include <cstdint>

#include <QList>
#include <QMetaType>
#include <QObject>
#include <QString>

#include "core/mavlink/vehicle_state.hpp"

namespace sar::gcs {

enum class FailsafeSeverity : std::uint8_t {
    Ok = 0,
    Warning = 1,
    Critical = 2,
};

struct FailsafeAlert {
    QString code;        // e.g. "LINK_LOST", "BATT_CRIT", "GPS_NO_FIX", "PREARM"
    FailsafeSeverity severity{FailsafeSeverity::Ok};
    QString title;       // Concise Turkish headline
    QString detail;      // Raw MAVLink detail or operator action hint
    qint64 timestamp_ms{0};
};

/// Mission Planner-grade ArduCopter Pre-Arm and In-Flight Failsafe evaluator.
/// Evaluates live VehicleState (link, battery, GPS fix/HDOP, packet loss) and
/// parses STATUSTEXT messages (PreArm:, EKF, Compass, Battery, Radio, Fence, Crash).
class FailsafeMonitor final : public QObject {
    Q_OBJECT

public:
    explicit FailsafeMonitor(QObject* parent = nullptr);

    void setBatteryThresholds(double warn_v, double crit_v, int warn_pct = 25);
    void setGpsThresholds(int min_sats, double warn_hdop, double crit_hdop);

    void evaluateState(const VehicleState& state, LinkState link_state, qint64 now_ms = 0);
    void ingestStatusText(const StatusLogEntry& entry, qint64 now_ms = 0);
    void clearLatchedMessages();

    [[nodiscard]] QList<FailsafeAlert> activeAlerts() const;
    [[nodiscard]] FailsafeSeverity highestSeverity() const noexcept;
    [[nodiscard]] bool isReadyToArm() const noexcept;

signals:
    void alertsChanged(const QList<sar::gcs::FailsafeAlert>& alerts,
                       sar::gcs::FailsafeSeverity highest);

private:
    void rebuildAlerts(qint64 now_ms);

    double batt_warn_v_{10.8};
    double batt_crit_v_{10.2};
    int batt_warn_pct_{25};
    int min_sats_{6};
    double hdop_warn_{2.0};
    double hdop_crit_{3.0};

    VehicleState last_state_{};
    LinkState last_link_state_{LinkState::Disconnected};
    bool has_state_{false};

    QList<FailsafeAlert> latched_statustext_alerts_;
    QList<FailsafeAlert> active_alerts_;
    FailsafeSeverity highest_severity_{FailsafeSeverity::Ok};
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::FailsafeSeverity)
Q_DECLARE_METATYPE(sar::gcs::FailsafeAlert)
