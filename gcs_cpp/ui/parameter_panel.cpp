#include "ui/parameter_panel.hpp"

#include <algorithm>
#include <cmath>

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QFileDialog>
#include <QFont>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

namespace sar::gcs {

namespace {

QString paramTypeToString(quint8 type) {
    switch (type) {
        case MAV_PARAM_TYPE_UINT8:  return QStringLiteral("UINT8");
        case MAV_PARAM_TYPE_INT8:   return QStringLiteral("INT8");
        case MAV_PARAM_TYPE_UINT16: return QStringLiteral("UINT16");
        case MAV_PARAM_TYPE_INT16:  return QStringLiteral("INT16");
        case MAV_PARAM_TYPE_UINT32: return QStringLiteral("UINT32");
        case MAV_PARAM_TYPE_INT32:  return QStringLiteral("INT32");
        case MAV_PARAM_TYPE_UINT64: return QStringLiteral("UINT64");
        case MAV_PARAM_TYPE_INT64:  return QStringLiteral("INT64");
        case MAV_PARAM_TYPE_REAL32: return QStringLiteral("REAL32");
        case MAV_PARAM_TYPE_REAL64: return QStringLiteral("REAL64");
        default:                    return QStringLiteral("TYPE(%1)").arg(type);
    }
}

QString formatParamValue(float value) {
    return QString::number(static_cast<double>(value), 'g', 7);
}

bool parseParamFloat(const QString& text, float& out_val) {
    const QString trimmed = text.trimmed();
    bool ok = false;
    float val = QLocale::c().toFloat(trimmed, &ok);
    if (!ok) {
        val = trimmed.toFloat(&ok);
    }
    if (!ok || !std::isfinite(val)) {
        return false;
    }
    out_val = val;
    return true;
}

bool matchesCategory(const QString& param_name, const QString& category) {
    if (category.isEmpty() || category == QStringLiteral("ALL")) {
        return true;
    }
    const QString up = param_name.toUpper();
    if (category == QStringLiteral("FAILSAFE")) {
        return up.startsWith(QStringLiteral("FS_")) || up.contains(QStringLiteral("FAILSAFE"));
    }
    if (category == QStringLiteral("BATT")) {
        return up.startsWith(QStringLiteral("BATT_")) || up.startsWith(QStringLiteral("MOT_BAT_"));
    }
    if (category == QStringLiteral("GPS_EKF")) {
        return up.startsWith(QStringLiteral("GPS_")) || up.startsWith(QStringLiteral("EK3_")) ||
               up.startsWith(QStringLiteral("EK2_")) || up.startsWith(QStringLiteral("COMPASS_"));
    }
    if (category == QStringLiteral("FENCE")) {
        return up.startsWith(QStringLiteral("FENCE_"));
    }
    if (category == QStringLiteral("SERIAL")) {
        return up.startsWith(QStringLiteral("SERIAL")) || up.startsWith(QStringLiteral("SR"));
    }
    if (category == QStringLiteral("PID")) {
        return up.startsWith(QStringLiteral("ATC_")) || up.startsWith(QStringLiteral("PSC_"));
    }
    if (category == QStringLiteral("RC")) {
        return up.startsWith(QStringLiteral("RC")) || up.startsWith(QStringLiteral("FLTMODE"));
    }
    if (category == QStringLiteral("MOT")) {
        return up.startsWith(QStringLiteral("MOT_")) || up.startsWith(QStringLiteral("FRAME_"));
    }
    return true;
}

} // namespace

ParameterPanel::ParameterPanel(ParameterManager* param_mgr, QWidget* parent)
    : QWidget(parent)
    , param_mgr_(param_mgr) {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(6);

    auto* top_row = new QHBoxLayout();
    top_row->setSpacing(4);

    search_edit_ = new QLineEdit(this);
    search_edit_->setObjectName(QStringLiteral("paramSearchEdit"));
    search_edit_->setPlaceholderText(QStringLiteral("Parametre ara (örn. FENCE_, WPNAV_)..."));
    search_edit_->setClearButtonEnabled(true);

    refresh_button_ = new QPushButton(QStringLiteral("Yenile (İndir)"), this);
    refresh_button_->setObjectName(QStringLiteral("refreshParamsButton"));
    refresh_button_->setProperty("role", QStringLiteral("primary"));

    write_button_ = new QPushButton(QStringLiteral("Değeri Yaz"), this);
    write_button_->setObjectName(QStringLiteral("writeParamButton"));
    write_button_->setProperty("role", QStringLiteral("warning"));

    export_button_ = new QPushButton(QStringLiteral(".param Dışa Aktar"), this);
    export_button_->setObjectName(QStringLiteral("exportParamsButton"));

    import_button_ = new QPushButton(QStringLiteral(".param İçe Aktar"), this);
    import_button_->setObjectName(QStringLiteral("importParamsButton"));

    top_row->addWidget(search_edit_, 1);
    top_row->addWidget(refresh_button_);
    top_row->addWidget(write_button_);
    top_row->addWidget(export_button_);
    top_row->addWidget(import_button_);
    root->addLayout(top_row);

    auto* filter_row = new QHBoxLayout();
    filter_row->setSpacing(6);

    category_combo_ = new QComboBox(this);
    category_combo_->setObjectName(QStringLiteral("paramCategoryCombo"));
    category_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    category_combo_->setMinimumContentsLength(10);
    category_combo_->addItem(QStringLiteral("Kategori: Tümü"), QStringLiteral("ALL"));
    category_combo_->addItem(QStringLiteral("Failsafe"), QStringLiteral("FAILSAFE"));
    category_combo_->addItem(QStringLiteral("Batarya / Güç"), QStringLiteral("BATT"));
    category_combo_->addItem(QStringLiteral("GPS / EKF / Pusula"), QStringLiteral("GPS_EKF"));
    category_combo_->addItem(QStringLiteral("Geofence"), QStringLiteral("FENCE"));
    category_combo_->addItem(QStringLiteral("Seri / TELEM"), QStringLiteral("SERIAL"));
    category_combo_->addItem(QStringLiteral("PID / Tutum"), QStringLiteral("PID"));
    category_combo_->addItem(QStringLiteral("RC / Modlar"), QStringLiteral("RC"));
    category_combo_->addItem(QStringLiteral("Motor / Frame"), QStringLiteral("MOT"));

    modified_only_check_ = new QCheckBox(QStringLiteral("Sadece Değişenler"), this);
    modified_only_check_->setObjectName(QStringLiteral("paramModifiedOnlyCheck"));

    revert_button_ = new QPushButton(QStringLiteral("Değişiklikleri Geri Al"), this);
    revert_button_->setObjectName(QStringLiteral("paramRevertButton"));

    safety_audit_button_ = new QPushButton(QStringLiteral("SAR Güvenlik Kontrolü"), this);
    safety_audit_button_->setObjectName(QStringLiteral("paramSafetyAuditButton"));

    filter_row->addWidget(category_combo_);
    filter_row->addWidget(modified_only_check_);
    filter_row->addStretch(1);
    filter_row->addWidget(revert_button_);
    filter_row->addWidget(safety_audit_button_);
    root->addLayout(filter_row);

    table_ = new QTableWidget(0, 4, this);
    table_->setObjectName(QStringLiteral("paramTable"));
    table_->setHorizontalHeaderLabels({
        QStringLiteral("Parametre"),
        QStringLiteral("Değer"),
        QStringLiteral("Tür"),
        QStringLiteral("İndeks"),
    });
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_->verticalHeader()->setVisible(false);
    table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    root->addWidget(table_, 1);

    auto* status_row = new QHBoxLayout();
    status_row->setSpacing(6);

    status_label_ = new QLabel(
        QStringLiteral("Henüz parametre indirilmedi — 'Yenile (İndir)' düğmesine basın."),
        this);
    status_label_->setObjectName(QStringLiteral("paramStatusLabel"));
    status_label_->setProperty("muted", true);

    progress_bar_ = new QProgressBar(this);
    progress_bar_->setObjectName(QStringLiteral("paramProgressBar"));
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(0);
    progress_bar_->setMaximumWidth(160);
    progress_bar_->setVisible(false);

    status_row->addWidget(status_label_, 1);
    status_row->addWidget(progress_bar_);
    root->addLayout(status_row);

    connect(search_edit_, &QLineEdit::textChanged, this, &ParameterPanel::applyFilter);
    connect(category_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        applyFilter(search_edit_->text());
    });
    connect(modified_only_check_, &QCheckBox::toggled, this, [this](bool) {
        applyFilter(search_edit_->text());
    });
    connect(revert_button_, &QPushButton::clicked, this, &ParameterPanel::handleRevertModified);
    connect(safety_audit_button_, &QPushButton::clicked, this, &ParameterPanel::handleSafetyAudit);
    connect(table_, &QTableWidget::itemChanged, this, &ParameterPanel::handleCellChanged);

    connect(refresh_button_, &QPushButton::clicked, this, [this]() {
        if (param_mgr_.isNull()) {
            return;
        }
        progress_bar_->setVisible(false);
        status_label_->setText(QStringLiteral("Parametreler araçtan indiriliyor..."));
        param_mgr_->requestAllParameters();
    });

    connect(write_button_, &QPushButton::clicked, this, &ParameterPanel::writeSelectedParameter);
    connect(export_button_, &QPushButton::clicked, this, &ParameterPanel::handleExportParams);
    connect(import_button_, &QPushButton::clicked, this, &ParameterPanel::handleImportParams);

    if (!param_mgr_.isNull()) {
        connect(param_mgr_, &ParameterManager::progressChanged, this,
                [this](int received, int total) {
                    if (total > 0) {
                        progress_bar_->setRange(0, total);
                        progress_bar_->setValue(received);
                        progress_bar_->setVisible(true);
                        status_label_->setText(
                            QStringLiteral("Parametreler indiriliyor: %1 / %2")
                                .arg(received)
                                .arg(total));
                    }
                });

        connect(param_mgr_, &ParameterManager::parametersSynced, this,
                [this](const QList<ParamEntry>& params) {
                    progress_bar_->setVisible(false);
                    populateTable(params);
                    status_label_->setText(
                        QStringLiteral("%1 parametre senkronize edildi.").arg(params.size()));
                });

        connect(param_mgr_, &ParameterManager::parameterSyncTimedOut, this,
                [this](const QList<quint16>& missing, const QString& reason) {
                    progress_bar_->setVisible(false);
                    if (!param_mgr_.isNull()) {
                        populateTable(param_mgr_->parameters());
                    }
                    status_label_->setText(
                        QStringLiteral("Parametre senkronizasyon hatası (%1 eksik): %2")
                            .arg(missing.size())
                            .arg(reason));
                });

        connect(param_mgr_, &ParameterManager::parameterUpdated, this,
                [this](const ParamEntry& entry) {
                    upsertParameterRow(entry);
                    status_label_->setText(
                        QStringLiteral("%1 = %2 güncellendi.")
                            .arg(entry.name, formatParamValue(entry.value)));
                });

        connect(param_mgr_, &ParameterManager::parameterWriteFailed, this,
                [this](const QString& name, const QString& reason) {
                    status_label_->setText(
                        QStringLiteral("%1 yazılamadı: %2").arg(name, reason));
                });

        const QList<ParamEntry> initial = param_mgr_->parameters();
        if (!initial.isEmpty()) {
            populateTable(initial);
            status_label_->setText(
                QStringLiteral("%1 parametre yüklü.").arg(initial.size()));
        }
    }
}

void ParameterPanel::populateTable(const QList<ParamEntry>& params) {
    QList<ParamEntry> sorted = params;
    std::sort(sorted.begin(), sorted.end(), [](const ParamEntry& a, const ParamEntry& b) {
        return a.name < b.name;
    });

    updating_table_ = true;
    original_values_.clear();
    table_->setRowCount(0);
    table_->setRowCount(sorted.size());

    for (int row = 0; row < sorted.size(); ++row) {
        const ParamEntry& entry = sorted[row];
        original_values_.insert(entry.name, entry.value);

        auto* name_item = new QTableWidgetItem(entry.name);
        name_item->setFlags(name_item->flags() & ~Qt::ItemIsEditable);

        auto* val_item = new QTableWidgetItem(formatParamValue(entry.value));
        val_item->setData(Qt::UserRole, entry.value);

        auto* type_item = new QTableWidgetItem(paramTypeToString(entry.type));
        type_item->setFlags(type_item->flags() & ~Qt::ItemIsEditable);
        type_item->setData(Qt::UserRole, entry.type);

        auto* idx_item = new QTableWidgetItem(QString::number(entry.index));
        idx_item->setFlags(idx_item->flags() & ~Qt::ItemIsEditable);
        idx_item->setTextAlignment(Qt::AlignCenter);

        table_->setItem(row, 0, name_item);
        table_->setItem(row, 1, val_item);
        table_->setItem(row, 2, type_item);
        table_->setItem(row, 3, idx_item);
    }
    updating_table_ = false;

    applyFilter(search_edit_->text());
}

void ParameterPanel::upsertParameterRow(const ParamEntry& entry) {
    updating_table_ = true;
    int matched_row = -1;
    for (int row = 0; row < table_->rowCount(); ++row) {
        const auto* name_item = table_->item(row, 0);
        if (name_item != nullptr && name_item->text() == entry.name) {
            matched_row = row;
            break;
        }
    }

    if (matched_row < 0) {
        matched_row = table_->rowCount();
        table_->insertRow(matched_row);
        auto* name_item = new QTableWidgetItem(entry.name);
        name_item->setFlags(name_item->flags() & ~Qt::ItemIsEditable);
        auto* val_item = new QTableWidgetItem();
        auto* type_item = new QTableWidgetItem();
        type_item->setFlags(type_item->flags() & ~Qt::ItemIsEditable);
        auto* idx_item = new QTableWidgetItem();
        idx_item->setFlags(idx_item->flags() & ~Qt::ItemIsEditable);
        idx_item->setTextAlignment(Qt::AlignCenter);

        table_->setItem(matched_row, 0, name_item);
        table_->setItem(matched_row, 1, val_item);
        table_->setItem(matched_row, 2, type_item);
        table_->setItem(matched_row, 3, idx_item);
    }

    if (auto* val_item = table_->item(matched_row, 1)) {
        val_item->setText(formatParamValue(entry.value));
        val_item->setData(Qt::UserRole, entry.value);
        original_values_.insert(entry.name, entry.value);
        QFont font = val_item->font();
        font.setBold(false);
        val_item->setFont(font);
        val_item->setForeground(QBrush());
    }
    if (auto* type_item = table_->item(matched_row, 2)) {
        type_item->setText(paramTypeToString(entry.type));
        type_item->setData(Qt::UserRole, entry.type);
    }
    if (auto* idx_item = table_->item(matched_row, 3)) {
        idx_item->setText(QString::number(entry.index));
    }
    updating_table_ = false;

    applyFilter(search_edit_->text());
}

void ParameterPanel::applyFilter(const QString& pattern) {
    const QString trimmed = pattern.trimmed();
    const QString cat = category_combo_ ? category_combo_->currentData().toString()
                                        : QStringLiteral("ALL");
    const bool only_mod = modified_only_check_ && modified_only_check_->isChecked();

    for (int row = 0; row < table_->rowCount(); ++row) {
        const auto* name_item = table_->item(row, 0);
        const auto* val_item = table_->item(row, 1);
        const QString name = name_item ? name_item->text() : QString();
        const bool text_ok = trimmed.isEmpty() || name.contains(trimmed, Qt::CaseInsensitive);
        const bool cat_ok = matchesCategory(name, cat);
        bool mod_ok = true;
        if (only_mod) {
            float parsed = 0.0f;
            const bool valid = val_item != nullptr && parseParamFloat(val_item->text(), parsed);
            const float orig = original_values_.value(name, parsed);
            mod_ok = valid && (std::fabs(parsed - orig) > 1e-6f);
        }
        table_->setRowHidden(row, !(text_ok && cat_ok && mod_ok));
    }
}

void ParameterPanel::handleRevertModified() {
    int reverted = 0;
    updating_table_ = true;
    for (int row = 0; row < table_->rowCount(); ++row) {
        const auto* name_item = table_->item(row, 0);
        auto* val_item = table_->item(row, 1);
        if (name_item == nullptr || val_item == nullptr) {
            continue;
        }
        const QString name = name_item->text();
        if (!original_values_.contains(name)) {
            continue;
        }
        const float orig = original_values_.value(name);
        float cur = orig;
        if (parseParamFloat(val_item->text(), cur) && std::fabs(cur - orig) > 1e-6f) {
            val_item->setText(formatParamValue(orig));
            val_item->setData(Qt::UserRole, orig);
            QFont f = val_item->font();
            f.setBold(false);
            val_item->setFont(f);
            val_item->setForeground(QBrush());
            ++reverted;
        }
    }
    updating_table_ = false;
    applyFilter(search_edit_->text());
    status_label_->setText(
        reverted > 0 ? QStringLiteral("%1 parametre değişikliği geri alındı.").arg(reverted)
                     : QStringLiteral("Geri alınacak değişiklik yok."));
}

void ParameterPanel::handleSafetyAudit() {
    QHash<QString, float> map;
    for (int row = 0; row < table_->rowCount(); ++row) {
        const auto* name_item = table_->item(row, 0);
        const auto* val_item = table_->item(row, 1);
        float v = 0.0f;
        if (name_item != nullptr && val_item != nullptr && parseParamFloat(val_item->text(), v)) {
            map.insert(name_item->text().toUpper(), v);
        }
    }
    if (map.isEmpty()) {
        status_label_->setText(QStringLiteral("SAR Güvenlik Kontrolü: Önce parametreleri indirin."));
        return;
    }
    QStringList issues;
    if (!map.contains(QStringLiteral("FS_THR_ENABLE")) || map.value(QStringLiteral("FS_THR_ENABLE")) < 1.0f) {
        issues.append(QStringLiteral("FS_THR_ENABLE kapalı"));
    }
    if (!map.contains(QStringLiteral("FS_BATT_ENABLE")) || map.value(QStringLiteral("FS_BATT_ENABLE")) < 1.0f) {
        issues.append(QStringLiteral("FS_BATT_ENABLE kapalı"));
    }
    if (!map.contains(QStringLiteral("FENCE_ENABLE")) || map.value(QStringLiteral("FENCE_ENABLE")) < 1.0f) {
        issues.append(QStringLiteral("FENCE_ENABLE kapalı"));
    }
    if (map.contains(QStringLiteral("SERIAL2_PROTOCOL")) &&
        std::fabs(map.value(QStringLiteral("SERIAL2_PROTOCOL")) - 2.0f) > 0.1f) {
        issues.append(QStringLiteral("SERIAL2_PROTOCOL != 2 (MAVLink2)"));
    }
    if (map.contains(QStringLiteral("ARMING_CHECK")) && map.value(QStringLiteral("ARMING_CHECK")) < 1.0f) {
        issues.append(QStringLiteral("ARMING_CHECK devre dışı"));
    }
    if (issues.isEmpty()) {
        status_label_->setText(QStringLiteral("SAR Güvenlik Kontrolü: OK — Temel failsafe & fence ayarları aktif."));
    } else {
        status_label_->setText(QStringLiteral("SAR Güvenlik Uyarısı: %1").arg(issues.join(QStringLiteral(" | "))));
    }
}

void ParameterPanel::writeSelectedParameter() {
    if (param_mgr_.isNull()) {
        return;
    }

    const int row = table_->currentRow();
    if (row < 0 || row >= table_->rowCount()) {
        status_label_->setText(QStringLiteral("Yazmak için tablodan bir parametre satırı seçin."));
        return;
    }

    const auto* name_item = table_->item(row, 0);
    const auto* val_item = table_->item(row, 1);
    const auto* type_item = table_->item(row, 2);
    if (name_item == nullptr || val_item == nullptr) {
        return;
    }

    float val = 0.0f;
    if (!parseParamFloat(val_item->text(), val)) {
        status_label_->setText(QStringLiteral("Geçersiz sayısal parametre değeri."));
        return;
    }

    const quint8 param_type = (type_item != nullptr && type_item->data(Qt::UserRole).isValid())
                                  ? static_cast<quint8>(type_item->data(Qt::UserRole).toUInt())
                                  : static_cast<quint8>(MAV_PARAM_TYPE_REAL32);
    status_label_->setText(QStringLiteral("%1 = %2 araca yazılıyor...")
                               .arg(name_item->text(), formatParamValue(val)));
    param_mgr_->setParameter(name_item->text(), val, param_type);
}

void ParameterPanel::handleExportParams() {
    if (param_mgr_.isNull()) {
        return;
    }

    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Parametre Dosyasını Dışa Aktar"),
        QStringLiteral("arducopter_params.param"),
        QStringLiteral("Parametre Dosyaları (*.param);;Tüm Dosyalar (*)"));
    if (path.isEmpty()) {
        return;
    }

    QString error;
    if (!param_mgr_->exportParamFile(path, &error)) {
        QMessageBox::warning(this, QStringLiteral("Dışa Aktarma Hatası"), error);
        return;
    }

    status_label_->setText(QStringLiteral("Parametreler dışa aktarıldı: %1").arg(path));
}

void ParameterPanel::handleImportParams() {
    if (param_mgr_.isNull()) {
        return;
    }

    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Parametre Dosyasını İçe Aktar"),
        QString(),
        QStringLiteral("Parametre Dosyaları (*.param);;Tüm Dosyalar (*)"));
    if (path.isEmpty()) {
        return;
    }

    QString error;
    const QList<ParamDiff> diffs = param_mgr_->diffAgainstFile(path, &error);
    if (!error.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("Dosya Okuma Hatası"), error);
        return;
    }

    if (diffs.isEmpty()) {
        QMessageBox::information(
            this,
            QStringLiteral("Fark Bulunamadı"),
            QStringLiteral("Dosyadaki tüm parametreler araçtaki değerlerle aynı."));
        return;
    }

    QStringList lines;
    constexpr int kMaxPreviewLines = 20;
    const int preview_count = std::min<int>(static_cast<int>(diffs.size()), kMaxPreviewLines);
    for (int i = 0; i < preview_count; ++i) {
        const ParamDiff& diff = diffs[i];
        if (diff.exists_on_vehicle) {
            lines.append(QStringLiteral("• %1: %2 → %3")
                             .arg(diff.name,
                                  formatParamValue(diff.current_value),
                                  formatParamValue(diff.file_value)));
        } else {
            lines.append(QStringLiteral("• %1: (araçta yok) → %2")
                             .arg(diff.name, formatParamValue(diff.file_value)));
        }
    }
    if (diffs.size() > kMaxPreviewLines) {
        lines.append(QStringLiteral("... ve %1 parametre daha").arg(diffs.size() - kMaxPreviewLines));
    }

    const QString summary = QStringLiteral(
        "Toplam %1 parametre araçtaki değerlerden farklı:\n\n%2\n\n"
        "Bu değişiklikleri araca yazmak istiyor musunuz?")
                                .arg(diffs.size())
                                .arg(lines.join(QLatin1Char('\n')));

    if (QMessageBox::question(
            this,
            QStringLiteral(".param İçe Aktarma Onayı"),
            summary,
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No) != QMessageBox::Yes) {
        return;
    }

    if (!param_mgr_->importParamFile(path, &error)) {
        QMessageBox::warning(this, QStringLiteral("İçe Aktarma Hatası"), error);
        return;
    }

    status_label_->setText(
        QStringLiteral("%1 parametre değişikliği yazma kuyruğuna eklendi.").arg(diffs.size()));
}

void ParameterPanel::handleCellChanged(QTableWidgetItem* item) {
    if (updating_table_ || item == nullptr || item->column() != 1) {
        return;
    }

    float parsed = 0.0f;
    updating_table_ = true;
    if (!parseParamFloat(item->text(), parsed)) {
        const float prev = item->data(Qt::UserRole).toFloat();
        item->setText(formatParamValue(prev));
        QFont font = item->font();
        font.setBold(false);
        item->setFont(font);
    } else {
        item->setText(formatParamValue(parsed));
        QFont font = item->font();
        const float orig = item->data(Qt::UserRole).toFloat();
        const bool changed = std::fabs(parsed - orig) > 1e-6f;
        font.setBold(changed);
        item->setFont(font);
        item->setForeground(changed ? QBrush(QColor(QStringLiteral("#E5B33A"))) : QBrush());
    }
    updating_table_ = false;
    if (modified_only_check_ != nullptr && modified_only_check_->isChecked()) {
        applyFilter(search_edit_->text());
    }
}

bool matchesCategory(const QString& param_name, const QString& category) {
    if (category.isEmpty() || category == QStringLiteral("ALL")) {
        return true;
    }
    const QString up = param_name.toUpper();
    if (category == QStringLiteral("FAILSAFE")) {
        return up.startsWith(QStringLiteral("FS_")) || up.contains(QStringLiteral("FAILSAFE"));
    }
    if (category == QStringLiteral("BATT")) {
        return up.startsWith(QStringLiteral("BATT_")) || up.startsWith(QStringLiteral("MOT_BAT_"));
    }
    if (category == QStringLiteral("GPS_EKF")) {
        return up.startsWith(QStringLiteral("GPS_")) || up.startsWith(QStringLiteral("EK3_")) ||
               up.startsWith(QStringLiteral("EK2_")) || up.startsWith(QStringLiteral("COMPASS_"));
    }
    if (category == QStringLiteral("FENCE")) {
        return up.startsWith(QStringLiteral("FENCE_"));
    }
    if (category == QStringLiteral("SERIAL")) {
        return up.startsWith(QStringLiteral("SERIAL")) || up.startsWith(QStringLiteral("SR"));
    }
    if (category == QStringLiteral("PID")) {
        return up.startsWith(QStringLiteral("ATC_")) || up.startsWith(QStringLiteral("PSC_"));
    }
    if (category == QStringLiteral("RC")) {
        return up.startsWith(QStringLiteral("RC")) || up.startsWith(QStringLiteral("FLTMODE"));
    }
    if (category == QStringLiteral("MOT")) {
        return up.startsWith(QStringLiteral("MOT_")) || up.startsWith(QStringLiteral("FRAME_"));
    }
    return true;
}

} // namespace sar::gcs
