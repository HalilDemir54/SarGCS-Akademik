#include "ui/mission_panel.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLocale>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextStream>
#include <QVBoxLayout>

#include "core/mavlink/mission_planner.hpp"

namespace sar::gcs {

namespace {

constexpr std::array<std::pair<quint16, const char*>, 5> kSupportedMissionCommands{{
    {16U, "NAV_WAYPOINT (16)"},
    {17U, "NAV_LOITER_UNLIM (17)"},
    {20U, "NAV_RETURN_TO_LAUNCH (20)"},
    {21U, "NAV_LAND (21)"},
    {22U, "NAV_TAKEOFF (22)"},
}};

QComboBox* makeCommandCombo(quint16 command, QWidget* parent) {
    auto* combo = new QComboBox(parent);
    int matched_index = -1;
    for (const auto& [cmd_id, label] : kSupportedMissionCommands) {
        combo->addItem(QString::fromLatin1(label), QVariant::fromValue(cmd_id));
        if (cmd_id == command) {
            matched_index = combo->count() - 1;
        }
    }
    if (matched_index < 0) {
        combo->addItem(QStringLiteral("CMD (%1)").arg(command), QVariant::fromValue(command));
        matched_index = combo->count() - 1;
    }
    combo->setCurrentIndex(matched_index);
    return combo;
}

bool parseTableDouble(const QString& text, double& out) {
    const QString trimmed = text.trimmed();
    bool ok = false;
    double val = QLocale::c().toDouble(trimmed, &ok);
    if (!ok) {
        val = trimmed.toDouble(&ok);
    }
    if (!ok || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

} // namespace

MissionPanel::MissionPanel(MissionManager* mission_mgr,
                           ParameterManager* param_mgr,
                           QWidget* parent)
    : QWidget(parent)
    , mission_mgr_(mission_mgr)
    , param_mgr_(param_mgr) {
    qRegisterMetaType<GeofenceConfig>("GeofenceConfig");
    qRegisterMetaType<QList<MissionItem>>("QList<MissionItem>");

    auto* root = new QHBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(8);

    // Left: Waypoint mission controls + table
    auto* left_col = new QVBoxLayout();
    left_col->setSpacing(6);

    auto* btn_grid = new QGridLayout();
    btn_grid->setSpacing(4);

    waypoint_edit_toggle_ = new QPushButton(QStringLiteral("Haritadan Nokta Ekle"), this);
    waypoint_edit_toggle_->setObjectName(QStringLiteral("waypointEditToggle"));
    waypoint_edit_toggle_->setCheckable(true);

    delete_selected_button_ = new QPushButton(QStringLiteral("Seçiliyi Sil"), this);
    delete_selected_button_->setObjectName(QStringLiteral("deleteWaypointButton"));

    clear_table_button_ = new QPushButton(QStringLiteral("Tabloyu Temizle"), this);
    clear_table_button_->setObjectName(QStringLiteral("clearTableButton"));

    upload_button_ = new QPushButton(QStringLiteral("Araca Yükle"), this);
    upload_button_->setObjectName(QStringLiteral("uploadMissionButton"));
    upload_button_->setProperty("role", QStringLiteral("primary"));

    download_button_ = new QPushButton(QStringLiteral("Araçtan İndir"), this);
    download_button_->setObjectName(QStringLiteral("downloadMissionButton"));

    clear_vehicle_button_ = new QPushButton(QStringLiteral("Aracı Temizle"), this);
    clear_vehicle_button_->setObjectName(QStringLiteral("clearVehicleMissionButton"));
    clear_vehicle_button_->setProperty("role", QStringLiteral("warning"));

    btn_grid->addWidget(waypoint_edit_toggle_, 0, 0);
    btn_grid->addWidget(delete_selected_button_, 0, 1);
    btn_grid->addWidget(clear_table_button_, 0, 2);
    btn_grid->addWidget(upload_button_, 1, 0);
    btn_grid->addWidget(download_button_, 1, 1);
    btn_grid->addWidget(clear_vehicle_button_, 1, 2);
    left_col->addLayout(btn_grid);

    // Compact SAR Mission Pattern Generator & QGC WPL I/O grid (2 rows to fit 1280x720)
    auto* pattern_grid = new QGridLayout();
    pattern_grid->setSpacing(4);

    pattern_combo_ = new QComboBox(this);
    pattern_combo_->setObjectName(QStringLiteral("patternCombo"));
    pattern_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    pattern_combo_->setMinimumContentsLength(8);
    pattern_combo_->addItem(QStringLiteral("SAR Izgara"), 0);
    pattern_combo_->addItem(QStringLiteral("Yörünge (Orbit)"), 1);

    pattern_size_spin_ = new QDoubleSpinBox(this);
    pattern_size_spin_->setObjectName(QStringLiteral("patternSizeSpin"));
    pattern_size_spin_->setRange(10.0, 2000.0);
    pattern_size_spin_->setValue(80.0);
    pattern_size_spin_->setSuffix(QStringLiteral(" m"));
    pattern_size_spin_->setToolTip(QStringLiteral("Izgara genişliği veya yörünge yarıçapı"));

    pattern_spacing_spin_ = new QDoubleSpinBox(this);
    pattern_spacing_spin_->setObjectName(QStringLiteral("patternSpacingSpin"));
    pattern_spacing_spin_->setRange(3.0, 200.0);
    pattern_spacing_spin_->setValue(15.0);
    pattern_spacing_spin_->setSuffix(QStringLiteral(" m"));
    pattern_spacing_spin_->setToolTip(QStringLiteral("Tarama hat aralığı"));

    pattern_alt_spin_ = new QDoubleSpinBox(this);
    pattern_alt_spin_->setObjectName(QStringLiteral("patternAltSpin"));
    pattern_alt_spin_->setRange(5.0, 200.0);
    pattern_alt_spin_->setValue(25.0);
    pattern_alt_spin_->setSuffix(QStringLiteral(" m"));
    pattern_alt_spin_->setToolTip(QStringLiteral("Uçuş irtifası (AGL)"));

    pattern_heading_spin_ = new QDoubleSpinBox(this);
    pattern_heading_spin_->setObjectName(QStringLiteral("patternHeadingSpin"));
    pattern_heading_spin_->setRange(0.0, 359.0);
    pattern_heading_spin_->setValue(0.0);
    pattern_heading_spin_->setSuffix(QStringLiteral("°"));
    pattern_heading_spin_->setToolTip(QStringLiteral("Izgara yön açısı"));

    generate_pattern_button_ = new QPushButton(QStringLiteral("Desen Üret"), this);
    generate_pattern_button_->setObjectName(QStringLiteral("generatePatternButton"));

    save_wpl_button_ = new QPushButton(QStringLiteral("WPL Kaydet"), this);
    save_wpl_button_->setObjectName(QStringLiteral("saveWplButton"));

    load_wpl_button_ = new QPushButton(QStringLiteral("WPL Yükle"), this);
    load_wpl_button_->setObjectName(QStringLiteral("loadWplButton"));

    pattern_grid->addWidget(pattern_combo_, 0, 0);
    pattern_grid->addWidget(pattern_size_spin_, 0, 1);
    pattern_grid->addWidget(pattern_spacing_spin_, 0, 2);
    pattern_grid->addWidget(pattern_alt_spin_, 0, 3);
    pattern_grid->addWidget(pattern_heading_spin_, 1, 0);
    pattern_grid->addWidget(generate_pattern_button_, 1, 1);
    pattern_grid->addWidget(save_wpl_button_, 1, 2);
    pattern_grid->addWidget(load_wpl_button_, 1, 3);
    left_col->addLayout(pattern_grid);

    table_ = new QTableWidget(0, 7, this);
    table_->setObjectName(QStringLiteral("missionTable"));
    table_->setHorizontalHeaderLabels({
        QStringLiteral("Sıra"),
        QStringLiteral("Komut"),
        QStringLiteral("Enlem"),
        QStringLiteral("Boylam"),
        QStringLiteral("İrtifa (m)"),
        QStringLiteral("Bekleme (sn)"),
        QStringLiteral("Yarıçap (m)"),
    });
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::SingleSelection);
    table_->verticalHeader()->setVisible(false);
    table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    for (int col = 2; col < 7; ++col) {
        table_->horizontalHeader()->setSectionResizeMode(col, QHeaderView::Stretch);
    }
    left_col->addWidget(table_, 1);

    auto* status_row = new QHBoxLayout();
    status_row->setSpacing(6);
    status_label_ = new QLabel(QStringLiteral("Henüz görev noktası yok..."), this);
    status_label_->setObjectName(QStringLiteral("missionStatusLabel"));
    status_label_->setProperty("muted", true);

    progress_bar_ = new QProgressBar(this);
    progress_bar_->setObjectName(QStringLiteral("missionProgressBar"));
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(0);
    progress_bar_->setMaximumWidth(140);
    progress_bar_->setVisible(false);

    status_row->addWidget(status_label_, 1);
    status_row->addWidget(progress_bar_);
    left_col->addLayout(status_row);

    mission_validation_label_ = new QLabel(QStringLiteral("Doğrulama: Görev boş."), this);
    mission_validation_label_->setObjectName(QStringLiteral("missionValidationLabel"));
    mission_validation_label_->setProperty("tabular", true);
    mission_validation_label_->setWordWrap(true);
    left_col->addWidget(mission_validation_label_);

    root->addLayout(left_col, 1);

    // Right: Geofence box
    auto* fence_group = new QGroupBox(QStringLiteral("Geofence (Güvenlik Çemberi)"), this);
    fence_group->setObjectName(QStringLiteral("geofenceGroup"));
    fence_group->setMinimumWidth(230);
    fence_group->setMaximumWidth(265);

    auto* fence_form = new QFormLayout(fence_group);
    fence_form->setContentsMargins(6, 10, 6, 6);
    fence_form->setSpacing(4);

    fence_enable_check_ = new QCheckBox(QStringLiteral("Etkin (FENCE_ENABLE)"), fence_group);
    fence_enable_check_->setObjectName(QStringLiteral("fenceEnableCheck"));
    fence_form->addRow(fence_enable_check_);

    fence_alt_spin_ = new QDoubleSpinBox(fence_group);
    fence_alt_spin_->setObjectName(QStringLiteral("fenceAltSpin"));
    fence_alt_spin_->setRange(5.0, 5000.0);
    fence_alt_spin_->setDecimals(1);
    fence_alt_spin_->setSingleStep(10.0);
    fence_alt_spin_->setValue(100.0);
    fence_alt_spin_->setSuffix(QStringLiteral(" m"));
    fence_form->addRow(QStringLiteral("Maks İrtifa:"), fence_alt_spin_);

    fence_radius_spin_ = new QDoubleSpinBox(fence_group);
    fence_radius_spin_->setObjectName(QStringLiteral("fenceRadiusSpin"));
    fence_radius_spin_->setRange(10.0, 50000.0);
    fence_radius_spin_->setDecimals(1);
    fence_radius_spin_->setSingleStep(25.0);
    fence_radius_spin_->setValue(200.0);
    fence_radius_spin_->setSuffix(QStringLiteral(" m"));
    fence_form->addRow(QStringLiteral("Maks Yarıçap:"), fence_radius_spin_);

    fence_action_combo_ = new QComboBox(fence_group);
    fence_action_combo_->setObjectName(QStringLiteral("fenceActionCombo"));
    fence_action_combo_->setToolTip(QStringLiteral("FENCE_ACTION"));
    fence_action_combo_->addItem(QStringLiteral("0 - Sadece Rapor"), 0);
    fence_action_combo_->addItem(QStringLiteral("1 - RTL veya Land"), 1);
    fence_action_combo_->addItem(QStringLiteral("2 - Her Zaman Land"), 2);
    fence_action_combo_->addItem(QStringLiteral("3 - Akıllı RTL / Land"), 3);
    fence_action_combo_->setCurrentIndex(1);
    fence_form->addRow(QStringLiteral("Eylem:"), fence_action_combo_);

    apply_geofence_button_ = new QPushButton(QStringLiteral("Geofence Uygula"), fence_group);
    apply_geofence_button_->setObjectName(QStringLiteral("applyGeofenceButton"));
    fence_form->addRow(apply_geofence_button_);

    root->addWidget(fence_group);

    // UI signal wiring
    connect(waypoint_edit_toggle_, &QPushButton::toggled,
            this, &MissionPanel::waypointEditModeToggled);

    connect(table_, &QTableWidget::itemChanged, this, &MissionPanel::handleCellChanged);

    connect(delete_selected_button_, &QPushButton::clicked, this, [this]() {
        const int row = table_->currentRow();
        if (row < 0 || row >= table_->rowCount()) {
            return;
        }
        updating_table_ = true;
        table_->removeRow(row);
        if (row < row_metadata_.size()) {
            row_metadata_.removeAt(row);
        }
        renumberRows();
        updating_table_ = false;
        updateEmptyStatus();
        emit missionItemsUpdated(items());
    });

    connect(clear_table_button_, &QPushButton::clicked, this, [this]() {
        updating_table_ = true;
        table_->setRowCount(0);
        row_metadata_.clear();
        updating_table_ = false;
        updateEmptyStatus();
        emit missionItemsUpdated(items());
    });

    connect(upload_button_, &QPushButton::clicked, this, [this]() {
        if (mission_mgr_.isNull()) {
            return;
        }
        progress_bar_->setVisible(false);
        status_label_->setText(QStringLiteral("Görev araca yükleniyor..."));
        mission_mgr_->uploadMission(items());
    });

    connect(download_button_, &QPushButton::clicked, this, [this]() {
        if (mission_mgr_.isNull()) {
            return;
        }
        progress_bar_->setVisible(false);
        status_label_->setText(QStringLiteral("Görev araçtan indiriliyor..."));
        mission_mgr_->downloadMission();
    });

    connect(clear_vehicle_button_, &QPushButton::clicked, this, [this]() {
        if (mission_mgr_.isNull()) {
            return;
        }
        progress_bar_->setVisible(false);
        status_label_->setText(QStringLiteral("Araçtaki görev temizleniyor..."));
        mission_mgr_->clearMission();
    });

    connect(apply_geofence_button_, &QPushButton::clicked, this, [this]() {
        const GeofenceConfig cfg = currentGeofenceConfig();
        if (!param_mgr_.isNull()) {
            MissionManager::applyGeofenceToParameters(*param_mgr_, cfg);
        }
        updateValidationBanner();
        emit geofenceChanged(cfg);
    });
    connect(generate_pattern_button_, &QPushButton::clicked, this, &MissionPanel::handleGeneratePattern);
    connect(save_wpl_button_, &QPushButton::clicked, this, &MissionPanel::handleSaveWpl);
    connect(load_wpl_button_, &QPushButton::clicked, this, &MissionPanel::handleLoadWpl);

    if (!mission_mgr_.isNull()) {
        connect(mission_mgr_, &MissionManager::progressChanged, this,
                [this](int completed, int total) {
                    if (total > 0) {
                        progress_bar_->setRange(0, total);
                        progress_bar_->setValue(completed);
                        progress_bar_->setVisible(true);
                        status_label_->setText(
                            QStringLiteral("Görev aktarımı: %1 / %2").arg(completed).arg(total));
                    }
                });
        connect(mission_mgr_, &MissionManager::missionUploaded, this,
                [this](bool success, const QString& msg) {
                    progress_bar_->setVisible(false);
                    status_label_->setText(
                        success ? QStringLiteral("Görev yüklendi: %1").arg(msg)
                                : QStringLiteral("Görev yükleme hatası: %1").arg(msg));
                });
        connect(mission_mgr_, &MissionManager::missionDownloaded, this,
                [this](const QList<MissionItem>& downloaded) {
                    progress_bar_->setVisible(false);
                    setItems(downloaded);
                    status_label_->setText(
                        downloaded.isEmpty()
                            ? QStringLiteral("Araçta kayıtlı görev yok.")
                            : QStringLiteral("Araçtan %1 görev noktası indirildi.")
                                  .arg(downloaded.size()));
                });
        connect(mission_mgr_, &MissionManager::missionCleared, this,
                [this](bool success, const QString& msg) {
                    progress_bar_->setVisible(false);
                    status_label_->setText(
                        success ? QStringLiteral("Araçtaki görev temizlendi.")
                                : QStringLiteral("Görev temizleme hatası: %1").arg(msg));
                });
        connect(mission_mgr_, &MissionManager::missionFailed, this,
                [this](const QString& error) {
                    progress_bar_->setVisible(false);
                    status_label_->setText(QStringLiteral("Görev hatası: %1").arg(error));
                });
    }
}

void MissionPanel::appendWaypoint(double lat, double lon) {
    if (!std::isfinite(lat) || !std::isfinite(lon) ||
        lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
        return;
    }

    MissionItem item;
    item.seq = static_cast<quint16>(table_->rowCount());
    item.command = 16U;
    item.lat = lat;
    item.lon = lon;
    item.alt_m = 25.0f;
    item.param1 = 0.0f;
    item.param2 = 2.0f;
    item.frame = 6U;
    item.current = (item.seq == 0U);
    item.autocontinue = true;

    updating_table_ = true;
    const int row = table_->rowCount();
    table_->insertRow(row);
    row_metadata_.push_back(item);
    insertRowForItem(row, item);
    updating_table_ = false;

    updateEmptyStatus();
    emit missionItemsUpdated(items());
}

void MissionPanel::setItems(const QList<MissionItem>& items_list) {
    updating_table_ = true;
    table_->setRowCount(0);
    row_metadata_.clear();
    row_metadata_.reserve(items_list.size());

    for (int i = 0; i < items_list.size(); ++i) {
        MissionItem item = items_list[i];
        item.seq = static_cast<quint16>(i);
        table_->insertRow(i);
        row_metadata_.push_back(item);
        insertRowForItem(i, item);
    }
    updating_table_ = false;

    updateEmptyStatus();
    emit missionItemsUpdated(items());
}

QList<MissionItem> MissionPanel::items() const {
    QList<MissionItem> result;
    const int count = table_->rowCount();
    result.reserve(count);

    for (int row = 0; row < count; ++row) {
        MissionItem item = (row < row_metadata_.size()) ? row_metadata_[row] : MissionItem{};
        item.seq = static_cast<quint16>(row);
        if (auto* combo = qobject_cast<QComboBox*>(table_->cellWidget(row, 1))) {
            item.command = combo->currentData().value<quint16>();
        }
        double val = 0.0;
        if (const auto* cell = table_->item(row, 2); cell != nullptr && parseTableDouble(cell->text(), val)) {
            item.lat = val;
        }
        if (const auto* cell = table_->item(row, 3); cell != nullptr && parseTableDouble(cell->text(), val)) {
            item.lon = val;
        }
        if (const auto* cell = table_->item(row, 4); cell != nullptr && parseTableDouble(cell->text(), val)) {
            item.alt_m = static_cast<float>(val);
        }
        if (const auto* cell = table_->item(row, 5); cell != nullptr && parseTableDouble(cell->text(), val)) {
            item.param1 = static_cast<float>(val);
        }
        if (const auto* cell = table_->item(row, 6); cell != nullptr && parseTableDouble(cell->text(), val)) {
            item.param2 = static_cast<float>(val);
        }
        result.push_back(item);
    }
    return result;
}

void MissionPanel::syncGeofenceFromParameters(const QList<ParamEntry>& params) {
    const GeofenceConfig cfg = MissionManager::geofenceFromParameters(params);
    if (cfg.type > 0) {
        fence_type_ = cfg.type;
    }

    {
        const QSignalBlocker b1(fence_enable_check_);
        const QSignalBlocker b2(fence_alt_spin_);
        const QSignalBlocker b3(fence_radius_spin_);
        const QSignalBlocker b4(fence_action_combo_);

        fence_enable_check_->setChecked(cfg.enabled);
        fence_alt_spin_->setValue(std::clamp(cfg.max_alt_m, fence_alt_spin_->minimum(), fence_alt_spin_->maximum()));
        fence_radius_spin_->setValue(std::clamp(cfg.max_radius_m, fence_radius_spin_->minimum(), fence_radius_spin_->maximum()));
        const int action_idx = fence_action_combo_->findData(cfg.action);
        if (action_idx >= 0) {
            fence_action_combo_->setCurrentIndex(action_idx);
        }
    }

    emit geofenceChanged(cfg);
}

void MissionPanel::insertRowForItem(int row, const MissionItem& item) {
    auto* seq_item = new QTableWidgetItem(QString::number(row));
    seq_item->setFlags(seq_item->flags() & ~Qt::ItemIsEditable);
    seq_item->setTextAlignment(Qt::AlignCenter);
    table_->setItem(row, 0, seq_item);

    auto* cmd_combo = makeCommandCombo(item.command, table_);
    connect(cmd_combo, qOverload<int>(&QComboBox::currentIndexChanged), this, [this, cmd_combo](int) {
        if (updating_table_) {
            return;
        }
        for (int r = 0; r < table_->rowCount() && r < row_metadata_.size(); ++r) {
            if (table_->cellWidget(r, 1) == cmd_combo) {
                row_metadata_[r].command = cmd_combo->currentData().value<quint16>();
                break;
            }
        }
        emit missionItemsUpdated(items());
    });
    table_->setCellWidget(row, 1, cmd_combo);

    table_->setItem(row, 2, new QTableWidgetItem(QString::number(item.lat, 'f', 7)));
    table_->setItem(row, 3, new QTableWidgetItem(QString::number(item.lon, 'f', 7)));
    table_->setItem(row, 4, new QTableWidgetItem(QString::number(static_cast<double>(item.alt_m), 'f', 1)));
    table_->setItem(row, 5, new QTableWidgetItem(QString::number(static_cast<double>(item.param1), 'f', 1)));
    table_->setItem(row, 6, new QTableWidgetItem(QString::number(static_cast<double>(item.param2), 'f', 1)));
}

void MissionPanel::renumberRows() {
    for (int row = 0; row < table_->rowCount(); ++row) {
        if (auto* seq_item = table_->item(row, 0)) {
            seq_item->setText(QString::number(row));
        }
        if (row < row_metadata_.size()) {
            row_metadata_[row].seq = static_cast<quint16>(row);
            row_metadata_[row].current = (row == 0);
        }
    }
}

void MissionPanel::updateEmptyStatus() {
    const int count = table_->rowCount();
    if (count == 0) {
        status_label_->setText(QStringLiteral("Henüz görev noktası yok..."));
    } else {
        status_label_->setText(QStringLiteral("%1 görev noktası listede.").arg(count));
    }
    updateValidationBanner();
}

void MissionPanel::setDefaultCenter(double lat_deg, double lon_deg) noexcept {
    if (std::isfinite(lat_deg) && std::isfinite(lon_deg) &&
        (std::abs(lat_deg) > 1e-6 || std::abs(lon_deg) > 1e-6)) {
        default_center_lat_ = lat_deg;
        default_center_lon_ = lon_deg;
    }
}

void MissionPanel::updateValidationBanner() {
    if (mission_validation_label_ == nullptr) {
        return;
    }
    const QList<MissionItem> cur = items();
    const MissionValidationReport rep = validateMission(cur, currentGeofenceConfig());
    if (cur.isEmpty()) {
        mission_validation_label_->setText(QStringLiteral("Doğrulama: Görev boş."));
        mission_validation_label_->setStyleSheet(QStringLiteral("color: #8D96A3;"));
        return;
    }
    QString summary = QStringLiteral("%1 WP | %2 m | ~%3 sn")
                          .arg(cur.size())
                          .arg(rep.total_distance_m, 0, 'f', 0)
                          .arg(rep.est_duration_s, 0, 'f', 0);
    if (!rep.ok) {
        summary += QStringLiteral(" | HATA: %1").arg(rep.errors.join(QStringLiteral("; ")));
        mission_validation_label_->setStyleSheet(QStringLiteral("color: #E05252; font-weight: bold;"));
    } else if (!rep.warnings.isEmpty()) {
        summary += QStringLiteral(" | UYARI: %1").arg(rep.warnings.join(QStringLiteral("; ")));
        mission_validation_label_->setStyleSheet(QStringLiteral("color: #E5B33A;"));
    } else {
        summary += QStringLiteral(" | Yüklemeye Hazır (OK)");
        mission_validation_label_->setStyleSheet(QStringLiteral("color: #4EBA78;"));
    }
    mission_validation_label_->setText(summary);
}

void MissionPanel::handleGeneratePattern() {
    const int kind = pattern_combo_->currentData().toInt();
    QList<MissionItem> generated;
    if (kind == 0) {
        SurveyGridParams p;
        p.center_lat = default_center_lat_;
        p.center_lon = default_center_lon_;
        p.width_m = pattern_size_spin_->value();
        p.height_m = std::max(20.0, pattern_size_spin_->value() * 0.8);
        p.spacing_m = pattern_spacing_spin_->value();
        p.altitude_m = pattern_alt_spin_->value();
        p.heading_deg = pattern_heading_spin_->value();
        p.include_rtl = true;
        generated = generateSarSurveyGrid(p);
    } else {
        OrbitMissionParams p;
        p.center_lat = default_center_lat_;
        p.center_lon = default_center_lon_;
        p.radius_m = pattern_size_spin_->value() * 0.5;
        p.altitude_m = pattern_alt_spin_->value();
        p.points = 12;
        p.clockwise = true;
        p.include_rtl = true;
        generated = generateOrbitMission(p);
    }
    setItems(generated);
    emit missionItemsUpdated(items());
}

void MissionPanel::handleSaveWpl() {
    const QString path = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Görev Kaydet (QGC WPL 110)"),
        QStringLiteral("sar_mission.waypoints"),
        QStringLiteral("Waypoints (*.waypoints *.txt);;Tüm Dosyalar (*)"));
    if (path.isEmpty()) {
        return;
    }
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(this, QStringLiteral("Kayıt Hatası"), QStringLiteral("Dosya yazılamadı."));
        return;
    }
    QTextStream ts(&f);
    ts << exportQgcWaypoints(items());
    status_label_->setText(QStringLiteral("Görev kaydedildi: %1").arg(path));
}

void MissionPanel::handleLoadWpl() {
    const QString path = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Görev Yükle (QGC WPL 110)"),
        QString(),
        QStringLiteral("Waypoints (*.waypoints *.txt);;Tüm Dosyalar (*)"));
    if (path.isEmpty()) {
        return;
    }
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        QMessageBox::warning(this, QStringLiteral("Okuma Hatası"), QStringLiteral("Dosya açılamadı."));
        return;
    }
    const QList<MissionItem> parsed = parseQgcWaypoints(QString::fromUtf8(f.readAll()));
    if (parsed.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("Biçim Hatası"), QStringLiteral("Geçerli QGC WPL 110 görevi bulunamadı."));
        return;
    }
    setItems(parsed);
    emit missionItemsUpdated(items());
}

void MissionPanel::handleCellChanged(QTableWidgetItem* item) {
    if (updating_table_ || item == nullptr) {
        return;
    }
    const int row = item->row();
    const int col = item->column();
    if (row < 0 || row >= row_metadata_.size() || col < 2 || col > 6) {
        return;
    }

    double parsed = 0.0;
    const bool valid_num = parseTableDouble(item->text(), parsed);
    bool in_range = valid_num;
    if (valid_num) {
        if (col == 2) {
            in_range = (parsed >= -90.0 && parsed <= 90.0);
        } else if (col == 3) {
            in_range = (parsed >= -180.0 && parsed <= 180.0);
        } else if (col == 4) {
            in_range = (parsed >= -500.0 && parsed <= 10000.0);
        } else {
            in_range = (parsed >= 0.0 && parsed <= 100000.0);
        }
    }

    MissionItem& meta = row_metadata_[row];
    updating_table_ = true;
    if (!in_range) {
        switch (col) {
            case 2: item->setText(QString::number(meta.lat, 'f', 7)); break;
            case 3: item->setText(QString::number(meta.lon, 'f', 7)); break;
            case 4: item->setText(QString::number(static_cast<double>(meta.alt_m), 'f', 1)); break;
            case 5: item->setText(QString::number(static_cast<double>(meta.param1), 'f', 1)); break;
            case 6: item->setText(QString::number(static_cast<double>(meta.param2), 'f', 1)); break;
            default: break;
        }
        updating_table_ = false;
        return;
    }

    switch (col) {
        case 2:
            meta.lat = parsed;
            item->setText(QString::number(parsed, 'f', 7));
            break;
        case 3:
            meta.lon = parsed;
            item->setText(QString::number(parsed, 'f', 7));
            break;
        case 4:
            meta.alt_m = static_cast<float>(parsed);
            item->setText(QString::number(parsed, 'f', 1));
            break;
        case 5:
            meta.param1 = static_cast<float>(parsed);
            item->setText(QString::number(parsed, 'f', 1));
            break;
        case 6:
            meta.param2 = static_cast<float>(parsed);
            item->setText(QString::number(parsed, 'f', 1));
            break;
        default:
            break;
    }
    updating_table_ = false;
    updateValidationBanner();
    emit missionItemsUpdated(items());
}

GeofenceConfig MissionPanel::currentGeofenceConfig() const {
    GeofenceConfig cfg;
    cfg.enabled = fence_enable_check_->isChecked();
    cfg.max_alt_m = fence_alt_spin_->value();
    cfg.max_radius_m = fence_radius_spin_->value();
    cfg.type = (fence_type_ > 0) ? fence_type_ : 3;
    cfg.action = fence_action_combo_->currentData().toInt();
    return cfg;
}

} // namespace sar::gcs
