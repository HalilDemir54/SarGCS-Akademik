#pragma once

#include <QHash>
#include <QList>
#include <QPointer>
#include <QWidget>

#include "core/mavlink/parameter_manager.hpp"

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;
class QTableWidget;
class QTableWidgetItem;

namespace sar::gcs {

/// Operational dock widget for inspecting, filtering, editing, and
/// importing/exporting ArduCopter parameters via ParameterManager.
class ParameterPanel final : public QWidget {
    Q_OBJECT

public:
    explicit ParameterPanel(ParameterManager* param_mgr, QWidget* parent = nullptr);

private:
    void populateTable(const QList<ParamEntry>& params);
    void upsertParameterRow(const ParamEntry& entry);
    void applyFilter(const QString& pattern);
    void writeSelectedParameter();
    void handleExportParams();
    void handleImportParams();
    void handleRevertModified();
    void handleSafetyAudit();
    void handleCellChanged(QTableWidgetItem* item);

    QPointer<ParameterManager> param_mgr_;

    QLineEdit* search_edit_{nullptr};
    QComboBox* category_combo_{nullptr};
    QCheckBox* modified_only_check_{nullptr};
    QPushButton* revert_button_{nullptr};
    QPushButton* safety_audit_button_{nullptr};
    QPushButton* refresh_button_{nullptr};
    QPushButton* write_button_{nullptr};
    QPushButton* export_button_{nullptr};
    QPushButton* import_button_{nullptr};

    QTableWidget* table_{nullptr};
    QProgressBar* progress_bar_{nullptr};
    QLabel* status_label_{nullptr};
    QHash<QString, float> original_values_;
    bool updating_table_{false};
};

} // namespace sar::gcs
