#pragma once

#include <QList>
#include <QWidget>

#include "core/mavlink/failsafe_monitor.hpp"

class QLabel;
class QPushButton;

namespace sar::gcs {

/// Single-row industrial avionics Failsafe & Pre-Arm status strip displayed
/// directly above the map (compact, high-contrast, zero clutter when OK).
class FailsafeBannerWidget final : public QWidget {
    Q_OBJECT

public:
    explicit FailsafeBannerWidget(QWidget* parent = nullptr);

    void setAlerts(const QList<FailsafeAlert>& alerts, FailsafeSeverity highest, LinkState link_state);

signals:
    void clearRequested();

private:
    QLabel* severity_label_{nullptr};
    QLabel* summary_label_{nullptr};
    QLabel* detail_label_{nullptr};
    QPushButton* clear_button_{nullptr};
};

} // namespace sar::gcs
