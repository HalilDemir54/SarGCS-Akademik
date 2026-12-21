#pragma once

#include <QHash>
#include <QWidget>

#include "core/mavlink/vehicle_state.hpp"

class QPlainTextEdit;
class QPushButton;
class QTableWidget;

namespace sar::gcs {

/// Operational dock widget showing color+prefix-coded MAVLink STATUSTEXT
/// logs alongside a live per-message-ID Hz rate inspector.
class MavlinkConsoleWidget final : public QWidget {
    Q_OBJECT

public:
    explicit MavlinkConsoleWidget(QWidget* parent = nullptr);

    void appendStatusText(const StatusLogEntry& entry);
    void updateMessageRates(const QHash<quint32, double>& rates_hz);

private:
    void resetLogWithWaitingLine();

    QPlainTextEdit* log_edit_{nullptr};
    QTableWidget* rates_table_{nullptr};
    QPushButton* clear_button_{nullptr};
    QHash<quint32, double> last_rates_hz_;
};

} // namespace sar::gcs
