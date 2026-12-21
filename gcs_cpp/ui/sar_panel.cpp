#include "ui/sar_panel.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

#include <QAbstractItemView>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHash>
#include <QHeaderView>
#include <QHostAddress>
#include <QItemSelectionModel>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QModelIndexList>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStyle>
#include <QTabWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>
#include <QVariant>

#include "core/map/tile_cache.hpp"
#include "core/sar/sar_bridge_server.hpp"
#include "core/sar/sar_detection_store.hpp"
#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

[[nodiscard]] double sanitizeFinite(double value, double fallback = 0.0) noexcept {
    return std::isfinite(value) ? value : fallback;
}

void repolishWidget(QWidget* widget) {
    if (widget != nullptr && widget->style() != nullptr) {
        widget->style()->unpolish(widget);
        widget->style()->polish(widget);
    }
}

void setBadgeVisual(QLabel* label, const QString& text, const char* role) {
    if (label == nullptr) {
        return;
    }
    label->setText(text);
    label->setProperty("badge", QString::fromLatin1(role));
    repolishWidget(label);
}

void setButtonRole(QPushButton* button, const char* role) {
    if (button == nullptr) {
        return;
    }
    button->setProperty("role", QString::fromLatin1(role));
    repolishWidget(button);
}

[[nodiscard]] QLabel* createPlainValueLabel(const QString& initial_text,
                                            const QString& object_name,
                                            QWidget* parent) {
    auto* label = new QLabel(initial_text, parent);
    label->setObjectName(object_name);
    label->setTextFormat(Qt::PlainText);
    label->setProperty("tabular", true);
    label->setWordWrap(true);
    label->setMinimumWidth(0);
    return label;
}

[[nodiscard]] QFrame* createMetricCard(const QString& title,
                                       const QString& value_object_name,
                                       QLabel*& out_value,
                                       QWidget* parent) {
    auto* card = new QFrame(parent);
    card->setProperty("card", true);
    card->setFrameShape(QFrame::StyledPanel);

    auto* layout = new QVBoxLayout(card);
    layout->setContentsMargins(6, 4, 6, 4);
    layout->setSpacing(2);

    auto* title_label = new QLabel(title, card);
    title_label->setProperty("muted", true);
    title_label->setTextFormat(Qt::PlainText);

    out_value = createPlainValueLabel(QStringLiteral("--"), value_object_name, card);

    layout->addWidget(title_label);
    layout->addWidget(out_value);
    return card;
}

[[nodiscard]] QScrollArea* wrapInVerticalScrollArea(QWidget* content, QWidget* parent) {
    auto* scroll = new QScrollArea(parent);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Expanding);
    scroll->setMinimumSize(180, 160);
    scroll->setWidget(content);
    return scroll;
}

[[nodiscard]] QString qStringFromView(std::string_view sv) {
    return QString::fromUtf8(sv.data(), static_cast<qsizetype>(sv.size()));
}

[[nodiscard]] QString labelForOperatorStatus(OperatorStatus status) {
    switch (status) {
        case OperatorStatus::Pending:
            return QStringLiteral("Bekleyen");
        case OperatorStatus::Confirmed:
            return QStringLiteral("Onaylı");
        case OperatorStatus::FalsePositive:
            return QStringLiteral("Yanlış Alarm");
    }
    return QStringLiteral("Bekleyen");
}

[[nodiscard]] QString shortLabelForVlmStatus(VlmStatus status) {
    switch (status) {
        case VlmStatus::NotRun:
            return QStringLiteral("Bekliyor");
        case VlmStatus::Queued:
            return QStringLiteral("Kuyruk");
        case VlmStatus::Running:
            return QStringLiteral("Analiz");
        case VlmStatus::Completed:
            return QStringLiteral("Hazır");
        case VlmStatus::Failed:
            return QStringLiteral("Hata");
        case VlmStatus::Unavailable:
            return QStringLiteral("Yok");
    }
    return QStringLiteral("Bekliyor");
}

[[nodiscard]] QTableWidgetItem* makeReadOnlyCell(const QString& text,
                                                 Qt::Alignment align = Qt::AlignVCenter | Qt::AlignLeft) {
    auto* item = new QTableWidgetItem(text);
    item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    item->setTextAlignment(align);
    return item;
}

[[nodiscard]] std::optional<QVariant> selectedRowUserRole(const QTableWidget* table) {
    if (table == nullptr || table->selectionModel() == nullptr) {
        return std::nullopt;
    }
    const QModelIndexList rows = table->selectionModel()->selectedRows();
    if (rows.isEmpty()) {
        return std::nullopt;
    }
    const QTableWidgetItem* id_item = table->item(rows.first().row(), 0);
    if (id_item == nullptr) {
        return std::nullopt;
    }
    return id_item->data(Qt::UserRole);
}

} // namespace

SarPanel::SarPanel(SarDetectionStore* store, SarBridgeServer* bridge, QWidget* parent)
    : QWidget(parent)
    , store_(store)
    , bridge_(bridge) {
    setMinimumWidth(0);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(4, 4, 4, 4);
    root->setSpacing(4);

    tabs_ = new QTabWidget(this);
    tabs_->setObjectName(QStringLiteral("sarTabs"));
    tabs_->setUsesScrollButtons(true);
    tabs_->setElideMode(Qt::ElideNone);
    tabs_->setMinimumWidth(0);

    tabs_->addTab(buildTargetsTab(), QStringLiteral("Tespitler"));
    tabs_->addTab(buildPiHealthControlTab(), QStringLiteral("Pi 5 Sağlık & Kontrol"));
    tabs_->addTab(buildExperimentGtTab(), QStringLiteral("Saha Ölçüm / Rapor"));

    root->addWidget(tabs_);

    connectStoreSignals();
    connectBridgeSignals();
    refreshAll();
}

QWidget* SarPanel::buildTargetsTab() {
    auto* tab = new QWidget(this);
    tab->setMinimumWidth(0);
    auto* layout = new QVBoxLayout(tab);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(6);

    auto* filter_row = new QHBoxLayout();
    filter_row->setSpacing(6);
    auto* filter_lbl = new QLabel(QStringLiteral("Filtre:"), tab);
    filter_lbl->setProperty("muted", true);

    filter_combo_ = new QComboBox(tab);
    filter_combo_->setObjectName(QStringLiteral("sarFilterCombo"));
    filter_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    filter_combo_->setMinimumContentsLength(8);
    filter_combo_->setMinimumWidth(0);
    filter_combo_->addItem(QStringLiteral("Tümü"), -1);
    filter_combo_->addItem(QStringLiteral("Bekleyen"), static_cast<int>(OperatorStatus::Pending));
    filter_combo_->addItem(QStringLiteral("Onaylı"), static_cast<int>(OperatorStatus::Confirmed));
    filter_combo_->addItem(QStringLiteral("Yanlış Alarm"),
                           static_cast<int>(OperatorStatus::FalsePositive));

    filter_row->addWidget(filter_lbl);
    filter_row->addWidget(filter_combo_, 1);
    layout->addLayout(filter_row);

    hide_false_positives_check_ = new QCheckBox(QStringLiteral("Yanlış alarmları gizle"), tab);
    hide_false_positives_check_->setObjectName(QStringLiteral("hideFalsePositivesCheck"));
    hide_false_positives_check_->setToolTip(
        QStringLiteral("Yanlış alarm olarak işaretlenen pinleri haritada gizle"));
    layout->addWidget(hide_false_positives_check_);

    targets_table_ = new QTableWidget(0, 7, tab);
    targets_table_->setObjectName(QStringLiteral("sarTargetsTable"));
    targets_table_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Expanding);
    targets_table_->setMinimumSize(180, 140);
    targets_table_->setHorizontalHeaderLabels({
        QStringLiteral("#ID"),
        QStringLiteral("Durum"),
        QStringLiteral("Güven"),
        QStringLiteral("Gecikme"),
        QStringLiteral("Gözlem"),
        QStringLiteral("VLM"),
        QStringLiteral("Koordinat"),
    });
    targets_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    targets_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    targets_table_->setSelectionMode(QAbstractItemView::SingleSelection);
    targets_table_->setAlternatingRowColors(true);
    targets_table_->verticalHeader()->setVisible(false);
    targets_table_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    targets_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    targets_table_->horizontalHeader()->setStretchLastSection(true);
    layout->addWidget(targets_table_, 1);

    auto* btn_col = new QVBoxLayout();
    btn_col->setSpacing(4);

    open_popup_button_ = new QPushButton(QStringLiteral("Detay / Pop-up Aç"), tab);
    open_popup_button_->setObjectName(QStringLiteral("sarOpenPopupButton"));
    open_popup_button_->setProperty("role", QStringLiteral("primary"));
    open_popup_button_->setMinimumWidth(0);
    open_popup_button_->setEnabled(false);

    focus_target_button_ = new QPushButton(QStringLiteral("Haritada Odakla"), tab);
    focus_target_button_->setObjectName(QStringLiteral("sarFocusTargetButton"));
    focus_target_button_->setMinimumWidth(0);
    focus_target_button_->setEnabled(false);

    btn_col->addWidget(open_popup_button_);
    btn_col->addWidget(focus_target_button_);
    layout->addLayout(btn_col);

    connect(filter_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        refreshTargetsTable();
    });

    connect(hide_false_positives_check_, &QCheckBox::toggled, this, [this](bool checked) {
        emit hideFalsePositivesToggled(checked);
    });

    connect(targets_table_, &QTableWidget::itemSelectionChanged, this, [this]() {
        const auto id_opt = selectedTargetIdFromTable();
        selected_target_id_ = id_opt;
        updateTargetActionButtons();
        if (id_opt.has_value() && !suppress_target_selected_signal_) {
            emit targetSelected(*id_opt);
        }
    });

    connect(targets_table_, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
        if (row < 0) {
            return;
        }
        const QTableWidgetItem* id_item = targets_table_->item(row, 0);
        if (id_item == nullptr) {
            return;
        }
        bool ok = false;
        const std::uint32_t target_id = id_item->data(Qt::UserRole).toUInt(&ok);
        if (ok && target_id > 0) {
            emit openTargetPopupRequested(target_id);
        }
    });

    connect(open_popup_button_, &QPushButton::clicked, this, [this]() {
        if (const auto id_opt = selectedTargetIdFromTable()) {
            emit openTargetPopupRequested(*id_opt);
        }
    });

    connect(focus_target_button_, &QPushButton::clicked, this, [this]() {
        if (const auto id_opt = selectedTargetIdFromTable()) {
            emit focusTargetRequested(*id_opt);
        }
    });

    return tab;
}

QWidget* SarPanel::buildPiHealthControlTab() {
    auto* content = new QWidget(this);
    content->setMinimumWidth(0);
    auto* root = new QVBoxLayout(content);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(8);

    // 1. TCP :14560 Bridge Server Card
    auto* server_card = new QFrame(content);
    server_card->setProperty("card", true);
    server_card->setFrameShape(QFrame::StyledPanel);
    auto* server_vbox = new QVBoxLayout(server_card);
    server_vbox->setContentsMargins(8, 8, 8, 8);
    server_vbox->setSpacing(6);

    auto* server_hdr = new QHBoxLayout();
    server_hdr->setSpacing(6);
    auto* server_title = new QLabel(QStringLiteral("TCP Köprü"), server_card);
    server_title->setProperty("muted", true);
    server_status_badge_ = new QLabel(QStringLiteral("DURDURULDU"), server_card);
    server_status_badge_->setObjectName(QStringLiteral("sarServerStatusBadge"));
    server_status_badge_->setTextFormat(Qt::PlainText);
    server_status_badge_->setAlignment(Qt::AlignCenter);
    setBadgeVisual(server_status_badge_, QStringLiteral("DURDURULDU"), "muted");
    server_hdr->addWidget(server_title);
    server_hdr->addStretch(1);
    server_hdr->addWidget(server_status_badge_);
    server_vbox->addLayout(server_hdr);

    auto* port_row = new QHBoxLayout();
    port_row->setSpacing(6);
    auto* port_lbl = new QLabel(QStringLiteral("Port:"), server_card);
    port_lbl->setProperty("muted", true);
    server_port_spin_ = new QSpinBox(server_card);
    server_port_spin_->setObjectName(QStringLiteral("sarServerPortSpin"));
    server_port_spin_->setRange(1, 65535);
    server_port_spin_->setValue(14560);
    server_port_spin_->setMinimumWidth(0);

    server_toggle_button_ = new QPushButton(QStringLiteral("Başlat"), server_card);
    server_toggle_button_->setObjectName(QStringLiteral("sarServerToggleButton"));
    server_toggle_button_->setMinimumWidth(0);
    setButtonRole(server_toggle_button_, "primary");

    port_row->addWidget(port_lbl);
    port_row->addWidget(server_port_spin_, 1);
    port_row->addWidget(server_toggle_button_, 1);
    server_vbox->addLayout(port_row);

    peer_label_ = new QLabel(QStringLiteral("Sunucu kapalı"), server_card);
    peer_label_->setObjectName(QStringLiteral("sarPeerLabel"));
    peer_label_->setTextFormat(Qt::PlainText);
    peer_label_->setProperty("muted", true);
    peer_label_->setWordWrap(true);
    peer_label_->setMinimumWidth(0);
    server_vbox->addWidget(peer_label_);

    root->addWidget(server_card);

    // 2. Live PI_HEALTH Metrics Group
    auto* health_group = new QGroupBox(QStringLiteral("Canlı Pi 5 Sağlık"), content);
    auto* health_vbox = new QVBoxLayout(health_group);
    health_vbox->setContentsMargins(6, 8, 6, 6);
    health_vbox->setSpacing(6);

    auto* health_grid = new QGridLayout();
    health_grid->setSpacing(4);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("FPS"), QStringLiteral("healthFpsValue"), health_fps_value_, health_group),
        0, 0);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("CPU Sıcaklık"), QStringLiteral("healthCpuTempValue"),
                         health_cpu_temp_value_, health_group),
        0, 1);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("CPU Yük"), QStringLiteral("healthCpuLoadValue"),
                         health_cpu_load_value_, health_group),
        1, 0);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("RAM"), QStringLiteral("healthMemValue"), health_mem_value_, health_group),
        1, 1);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("Kuyruk"), QStringLiteral("healthUnsyncedValue"),
                         health_unsynced_value_, health_group),
        2, 0);
    health_grid->addWidget(
        createMetricCard(QStringLiteral("Wi-Fi RSSI"), QStringLiteral("healthRssiValue"),
                         health_rssi_value_, health_group),
        2, 1);
    health_vbox->addLayout(health_grid);

    auto* badges_col = new QVBoxLayout();
    badges_col->setSpacing(4);
    health_camera_badge_ = new QLabel(QStringLiteral("KAMERA: --"), health_group);
    health_camera_badge_->setObjectName(QStringLiteral("healthCameraBadge"));
    health_camera_badge_->setTextFormat(Qt::PlainText);
    health_camera_badge_->setAlignment(Qt::AlignCenter);
    setBadgeVisual(health_camera_badge_, QStringLiteral("KAMERA: --"), "muted");

    health_mavlink_badge_ = new QLabel(QStringLiteral("MAVLINK: --"), health_group);
    health_mavlink_badge_->setObjectName(QStringLiteral("healthMavlinkBadge"));
    health_mavlink_badge_->setTextFormat(Qt::PlainText);
    health_mavlink_badge_->setAlignment(Qt::AlignCenter);
    setBadgeVisual(health_mavlink_badge_, QStringLiteral("MAVLINK: --"), "muted");

    badges_col->addWidget(health_camera_badge_);
    badges_col->addWidget(health_mavlink_badge_);
    health_vbox->addLayout(badges_col);

    auto* model_row = new QHBoxLayout();
    model_row->setSpacing(6);
    auto* active_model_lbl = new QLabel(QStringLiteral("Aktif Model:"), health_group);
    active_model_lbl->setProperty("muted", true);
    health_model_value_ = createPlainValueLabel(QStringLiteral("--"), QStringLiteral("healthModelValue"), health_group);
    model_row->addWidget(active_model_lbl);
    model_row->addWidget(health_model_value_, 1);
    health_vbox->addLayout(model_row);

    root->addWidget(health_group);

    // 3. Quick Control Commands Group
    auto* cmd_group = new QGroupBox(QStringLiteral("Vizyon Kontrolü"), content);
    auto* cmd_vbox = new QVBoxLayout(cmd_group);
    cmd_vbox->setContentsMargins(6, 8, 6, 6);
    cmd_vbox->setSpacing(6);

    auto* quick_grid = new QGridLayout();
    quick_grid->setSpacing(4);
    pause_vision_button_ = new QPushButton(QStringLiteral("Duraklat"), cmd_group);
    pause_vision_button_->setObjectName(QStringLiteral("pauseVisionButton"));
    pause_vision_button_->setMinimumWidth(0);

    resume_vision_button_ = new QPushButton(QStringLiteral("Devam"), cmd_group);
    resume_vision_button_->setObjectName(QStringLiteral("resumeVisionButton"));
    resume_vision_button_->setMinimumWidth(0);

    capture_now_button_ = new QPushButton(QStringLiteral("Anlık Çek"), cmd_group);
    capture_now_button_->setObjectName(QStringLiteral("captureNowButton"));
    capture_now_button_->setMinimumWidth(0);
    setButtonRole(capture_now_button_, "primary");

    quick_grid->addWidget(pause_vision_button_, 0, 0);
    quick_grid->addWidget(resume_vision_button_, 0, 1);
    quick_grid->addWidget(capture_now_button_, 1, 0, 1, 2);
    cmd_vbox->addLayout(quick_grid);

    auto* param_grid = new QGridLayout();
    param_grid->setSpacing(4);

    model_combo_ = new QComboBox(cmd_group);
    model_combo_->setObjectName(QStringLiteral("modelCombo"));
    model_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    model_combo_->setMinimumContentsLength(8);
    model_combo_->setMinimumWidth(0);
    model_combo_->addItems({
        QStringLiteral("yolo11n"),
        QStringLiteral("yolo11s"),
        QStringLiteral("yolo11m"),
        QStringLiteral("yolo11n-visdrone"),
    });
    apply_model_button_ = new QPushButton(QStringLiteral("Model"), cmd_group);
    apply_model_button_->setObjectName(QStringLiteral("applyModelButton"));
    apply_model_button_->setMinimumWidth(0);

    dedup_radius_spin_ = new QDoubleSpinBox(cmd_group);
    dedup_radius_spin_->setObjectName(QStringLiteral("dedupRadiusSpin"));
    dedup_radius_spin_->setRange(0.5, 50.0);
    dedup_radius_spin_->setSingleStep(0.5);
    dedup_radius_spin_->setDecimals(1);
    dedup_radius_spin_->setSuffix(QStringLiteral(" m"));
    dedup_radius_spin_->setValue(5.0);
    dedup_radius_spin_->setMinimumWidth(0);
    apply_dedup_button_ = new QPushButton(QStringLiteral("Yarıçap"), cmd_group);
    apply_dedup_button_->setObjectName(QStringLiteral("applyDedupButton"));
    apply_dedup_button_->setMinimumWidth(0);

    geo_mode_combo_ = new QComboBox(cmd_group);
    geo_mode_combo_->setObjectName(QStringLiteral("geoModeCombo"));
    geo_mode_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    geo_mode_combo_->setMinimumContentsLength(8);
    geo_mode_combo_->setMinimumWidth(0);
    geo_mode_combo_->addItem(QStringLiteral("attitude_compensated"),
                             QStringLiteral("attitude_compensated"));
    geo_mode_combo_->addItem(QStringLiteral("level_vehicle"),
                             QStringLiteral("level_vehicle"));
    apply_geo_mode_button_ = new QPushButton(QStringLiteral("Geo Mod"), cmd_group);
    apply_geo_mode_button_->setObjectName(QStringLiteral("applyGeoModeButton"));
    apply_geo_mode_button_->setMinimumWidth(0);

    param_grid->addWidget(model_combo_, 0, 0);
    param_grid->addWidget(apply_model_button_, 0, 1);
    param_grid->addWidget(dedup_radius_spin_, 1, 0);
    param_grid->addWidget(apply_dedup_button_, 1, 1);
    param_grid->addWidget(geo_mode_combo_, 2, 0);
    param_grid->addWidget(apply_geo_mode_button_, 2, 1);
    param_grid->setColumnStretch(0, 2);
    param_grid->setColumnStretch(1, 1);
    cmd_vbox->addLayout(param_grid);

    root->addWidget(cmd_group);

    // 4. 2-Axis Camera Mount / Gimbal Group
    auto* mount_group = new QGroupBox(QStringLiteral("Kamera Montajı"), content);
    auto* mount_vbox = new QVBoxLayout(mount_group);
    mount_vbox->setContentsMargins(6, 8, 6, 6);
    mount_vbox->setSpacing(6);

    auto* mount_sub = new QLabel(QStringLiteral("2-Eksen Gimbal / Burun Açısı"), mount_group);
    mount_sub->setProperty("muted", true);
    mount_sub->setWordWrap(true);
    mount_vbox->addWidget(mount_sub);

    auto* mount_form = new QFormLayout();
    mount_form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    mount_form->setContentsMargins(0, 0, 0, 0);
    mount_form->setSpacing(4);

    mount_pitch_spin_ = new QDoubleSpinBox(mount_group);
    mount_pitch_spin_->setObjectName(QStringLiteral("mountPitchSpin"));
    mount_pitch_spin_->setRange(-90.0, 90.0);
    mount_pitch_spin_->setSingleStep(1.0);
    mount_pitch_spin_->setDecimals(1);
    mount_pitch_spin_->setSuffix(QStringLiteral(" °"));
    mount_pitch_spin_->setValue(-75.0);
    mount_pitch_spin_->setMinimumWidth(0);

    mount_roll_spin_ = new QDoubleSpinBox(mount_group);
    mount_roll_spin_->setObjectName(QStringLiteral("mountRollSpin"));
    mount_roll_spin_->setRange(-90.0, 90.0);
    mount_roll_spin_->setSingleStep(1.0);
    mount_roll_spin_->setDecimals(1);
    mount_roll_spin_->setSuffix(QStringLiteral(" °"));
    mount_roll_spin_->setValue(0.0);
    mount_roll_spin_->setMinimumWidth(0);

    mount_yaw_spin_ = new QDoubleSpinBox(mount_group);
    mount_yaw_spin_->setObjectName(QStringLiteral("mountYawSpin"));
    mount_yaw_spin_->setRange(-180.0, 360.0);
    mount_yaw_spin_->setSingleStep(1.0);
    mount_yaw_spin_->setDecimals(1);
    mount_yaw_spin_->setSuffix(QStringLiteral(" °"));
    mount_yaw_spin_->setValue(0.0);
    mount_yaw_spin_->setMinimumWidth(0);

    mount_frame_combo_ = new QComboBox(mount_group);
    mount_frame_combo_->setObjectName(QStringLiteral("mountFrameCombo"));
    mount_frame_combo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    mount_frame_combo_->setMinimumContentsLength(8);
    mount_frame_combo_->setMinimumWidth(0);
    mount_frame_combo_->addItem(QStringLiteral("body_fixed"), QStringLiteral("body_fixed"));
    mount_frame_combo_->addItem(QStringLiteral("earth_stabilized"),
                                QStringLiteral("earth_stabilized"));
    mount_frame_combo_->addItem(QStringLiteral("earth_yaw_stabilized"),
                                QStringLiteral("earth_yaw_stabilized"));

    mount_form->addRow(QStringLiteral("Pitch:"), mount_pitch_spin_);
    mount_form->addRow(QStringLiteral("Roll:"), mount_roll_spin_);
    mount_form->addRow(QStringLiteral("Yaw:"), mount_yaw_spin_);
    mount_form->addRow(QStringLiteral("Çerçeve:"), mount_frame_combo_);
    mount_vbox->addLayout(mount_form);

    apply_mount_button_ = new QPushButton(QStringLiteral("Montaj Açısı Gönder"), mount_group);
    apply_mount_button_->setObjectName(QStringLiteral("applyMountButton"));
    apply_mount_button_->setMinimumWidth(0);
    setButtonRole(apply_mount_button_, "warning");
    mount_vbox->addWidget(apply_mount_button_);

    vision_cmd_feedback_label_ = new QLabel(QStringLiteral("Henüz komut gönderilmedi."), mount_group);
    vision_cmd_feedback_label_->setObjectName(QStringLiteral("visionCmdFeedbackLabel"));
    vision_cmd_feedback_label_->setTextFormat(Qt::PlainText);
    vision_cmd_feedback_label_->setProperty("muted", true);
    vision_cmd_feedback_label_->setWordWrap(true);
    vision_cmd_feedback_label_->setMinimumWidth(0);
    mount_vbox->addWidget(vision_cmd_feedback_label_);

    root->addWidget(mount_group);
    root->addStretch(1);

    connect(server_toggle_button_, &QPushButton::clicked, this, [this]() {
        toggleServerListening();
    });

    connect(pause_vision_button_, &QPushButton::clicked, this, [this]() {
        sendVisionCommand(sar::msg::VisionCmdAction::Pause, QJsonObject{});
    });

    connect(resume_vision_button_, &QPushButton::clicked, this, [this]() {
        sendVisionCommand(sar::msg::VisionCmdAction::Resume, QJsonObject{});
    });

    connect(capture_now_button_, &QPushButton::clicked, this, [this]() {
        sendVisionCommand(sar::msg::VisionCmdAction::CaptureNow, QJsonObject{});
    });

    connect(apply_model_button_, &QPushButton::clicked, this, [this]() {
        QJsonObject params;
        params.insert(QStringLiteral("model_name"), model_combo_->currentText());
        sendVisionCommand(sar::msg::VisionCmdAction::SetModel, params);
    });

    connect(apply_dedup_button_, &QPushButton::clicked, this, [this]() {
        const double radius_m = dedup_radius_spin_->value();
        if (!store_.isNull()) {
            (void)store_->setDeduplicationRadiusMeters(radius_m);
        }
        QJsonObject params;
        params.insert(QStringLiteral("dedup_radius_m"), radius_m);
        sendVisionCommand(sar::msg::VisionCmdAction::SetDedupRadius, params);
        if (bridge_.isNull() || !bridge_->hasClient()) {
            vision_cmd_feedback_label_->setText(
                QStringLiteral("Yerel dedup yarıçapı güncellendi: %1 m (Pi 5 bağlı değil)")
                    .arg(radius_m, 0, 'f', 1));
        }
    });

    connect(apply_geo_mode_button_, &QPushButton::clicked, this, [this]() {
        QString geo_mode = geo_mode_combo_->currentData().toString();
        if (geo_mode.isEmpty()) {
            geo_mode = geo_mode_combo_->currentText();
        }
        QJsonObject params;
        params.insert(QStringLiteral("geo_mode"), geo_mode);
        sendVisionCommand(sar::msg::VisionCmdAction::SetGeoMode, params);
    });

    connect(apply_mount_button_, &QPushButton::clicked, this, [this]() {
        QString frame = mount_frame_combo_->currentData().toString();
        if (frame.isEmpty()) {
            frame = mount_frame_combo_->currentText();
        }
        QJsonObject params;
        params.insert(QStringLiteral("pitch_deg"), mount_pitch_spin_->value());
        params.insert(QStringLiteral("roll_deg"), mount_roll_spin_->value());
        params.insert(QStringLiteral("yaw_deg"), mount_yaw_spin_->value());
        params.insert(QStringLiteral("frame"), frame);
        sendVisionCommand(sar::msg::VisionCmdAction::SetCameraMount, params);
    });

    return wrapInVerticalScrollArea(content, this);
}

QWidget* SarPanel::buildExperimentGtTab() {
    auto* content = new QWidget(this);
    content->setMinimumWidth(0);
    auto* root = new QVBoxLayout(content);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(8);

    // 1. Ground-Truth Points Group
    auto* gt_group = new QGroupBox(QStringLiteral("GT Noktaları"), content);
    auto* gt_vbox = new QVBoxLayout(gt_group);
    gt_vbox->setContentsMargins(6, 8, 6, 6);
    gt_vbox->setSpacing(6);

    auto* gt_form = new QFormLayout();
    gt_form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    gt_form->setContentsMargins(0, 0, 0, 0);
    gt_form->setSpacing(4);

    gt_label_edit_ = new QLineEdit(gt_group);
    gt_label_edit_->setObjectName(QStringLiteral("gtLabelEdit"));
    gt_label_edit_->setPlaceholderText(QStringLiteral("Örn. GT-1"));
    gt_label_edit_->setMinimumWidth(0);

    gt_lat_spin_ = new QDoubleSpinBox(gt_group);
    gt_lat_spin_->setObjectName(QStringLiteral("gtLatSpin"));
    gt_lat_spin_->setRange(-90.0, 90.0);
    gt_lat_spin_->setDecimals(6);
    gt_lat_spin_->setSingleStep(0.000010);
    gt_lat_spin_->setValue(TileCache::kDefaultHomeLat);
    gt_lat_spin_->setMinimumWidth(0);

    gt_lon_spin_ = new QDoubleSpinBox(gt_group);
    gt_lon_spin_->setObjectName(QStringLiteral("gtLonSpin"));
    gt_lon_spin_->setRange(-180.0, 180.0);
    gt_lon_spin_->setDecimals(6);
    gt_lon_spin_->setSingleStep(0.000010);
    gt_lon_spin_->setValue(TileCache::kDefaultHomeLon);
    gt_lon_spin_->setMinimumWidth(0);

    gt_form->addRow(QStringLiteral("Etiket:"), gt_label_edit_);
    gt_form->addRow(QStringLiteral("Enlem:"), gt_lat_spin_);
    gt_form->addRow(QStringLiteral("Boylam:"), gt_lon_spin_);
    gt_vbox->addLayout(gt_form);

    gt_pick_map_button_ = new QPushButton(QStringLiteral("Haritadan Seç"), gt_group);
    gt_pick_map_button_->setObjectName(QStringLiteral("gtPickMapButton"));
    gt_pick_map_button_->setCheckable(true);
    gt_pick_map_button_->setMinimumWidth(0);
    gt_vbox->addWidget(gt_pick_map_button_);

    auto* gt_btn_row = new QHBoxLayout();
    gt_btn_row->setSpacing(6);
    gt_add_button_ = new QPushButton(QStringLiteral("GT Ekle"), gt_group);
    gt_add_button_->setObjectName(QStringLiteral("gtAddButton"));
    gt_add_button_->setMinimumWidth(0);
    setButtonRole(gt_add_button_, "primary");

    gt_remove_button_ = new QPushButton(QStringLiteral("Seçili Sil"), gt_group);
    gt_remove_button_->setObjectName(QStringLiteral("gtRemoveButton"));
    gt_remove_button_->setToolTip(QStringLiteral("Tabloda seçili Ground-Truth noktasını sil"));
    gt_remove_button_->setMinimumWidth(0);
    setButtonRole(gt_remove_button_, "danger");

    gt_btn_row->addWidget(gt_add_button_, 1);
    gt_btn_row->addWidget(gt_remove_button_, 1);
    gt_vbox->addLayout(gt_btn_row);

    show_gt_errors_check_ = new QCheckBox(QStringLiteral("GT hata çizgileri"), gt_group);
    show_gt_errors_check_->setObjectName(QStringLiteral("showGtErrorsCheck"));
    show_gt_errors_check_->setToolTip(QStringLiteral("Haritada Ground-Truth hata çizgilerini göster"));
    show_gt_errors_check_->setChecked(true);
    gt_vbox->addWidget(show_gt_errors_check_);

    gt_table_ = new QTableWidget(0, 4, gt_group);
    gt_table_->setObjectName(QStringLiteral("gtTable"));
    gt_table_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    gt_table_->setMinimumSize(180, 110);
    gt_table_->setMaximumHeight(180);
    gt_table_->setHorizontalHeaderLabels({
        QStringLiteral("ID"),
        QStringLiteral("Etiket"),
        QStringLiteral("Enlem"),
        QStringLiteral("Boylam"),
    });
    gt_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    gt_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    gt_table_->setSelectionMode(QAbstractItemView::SingleSelection);
    gt_table_->setAlternatingRowColors(true);
    gt_table_->verticalHeader()->setVisible(false);
    gt_table_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    gt_table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    gt_table_->horizontalHeader()->setStretchLastSection(true);
    gt_vbox->addWidget(gt_table_);

    root->addWidget(gt_group);

    // 2. Field KPI Summary Card
    auto* kpi_group = new QGroupBox(QStringLiteral("KPI Özeti"), content);
    auto* kpi_vbox = new QVBoxLayout(kpi_group);
    kpi_vbox->setContentsMargins(6, 8, 6, 6);
    kpi_vbox->setSpacing(6);

    auto* kpi_card = new QFrame(kpi_group);
    kpi_card->setProperty("card", true);
    kpi_card->setFrameShape(QFrame::StyledPanel);
    auto* kpi_form = new QFormLayout(kpi_card);
    kpi_form->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    kpi_form->setContentsMargins(8, 8, 8, 8);
    kpi_form->setSpacing(5);

    kpi_detections_value_ = createPlainValueLabel(QStringLiteral("0"), QStringLiteral("kpiDetectionsValue"), kpi_card);
    kpi_targets_value_ = createPlainValueLabel(QStringLiteral("0"), QStringLiteral("kpiTargetsValue"), kpi_card);
    kpi_dup_ratio_value_ = createPlainValueLabel(QStringLiteral("0.0 %"), QStringLiteral("kpiDupRatioValue"), kpi_card);
    kpi_latency_value_ = createPlainValueLabel(QStringLiteral("0 ms"), QStringLiteral("kpiLatencyValue"), kpi_card);
    kpi_fps_value_ = createPlainValueLabel(QStringLiteral("0.0 FPS"), QStringLiteral("kpiFpsValue"), kpi_card);
    kpi_pos_error_value_ = createPlainValueLabel(QStringLiteral("-- m (N=0)"), QStringLiteral("kpiPosErrorValue"), kpi_card);

    kpi_form->addRow(QStringLiteral("Toplam Tespit:"), kpi_detections_value_);
    kpi_form->addRow(QStringLiteral("Tekil Pinler:"), kpi_targets_value_);
    kpi_form->addRow(QStringLiteral("Tekrar Oranı:"), kpi_dup_ratio_value_);
    kpi_form->addRow(QStringLiteral("Ort. Gecikme:"), kpi_latency_value_);
    kpi_form->addRow(QStringLiteral("Ort. Pi FPS:"), kpi_fps_value_);
    kpi_form->addRow(QStringLiteral("Konum Hatası:"), kpi_pos_error_value_);
    kpi_vbox->addWidget(kpi_card);

    export_sar_csv_button_ = new QPushButton(QStringLiteral("SAR CSV Dışa Aktar..."), kpi_group);
    export_sar_csv_button_->setObjectName(QStringLiteral("exportSarCsvButton"));
    export_sar_csv_button_->setToolTip(
        QStringLiteral("SAR tespit, GT hata, Pi 5 sağlık ve KPI özet CSV dosyalarını dışa aktar"));
    export_sar_csv_button_->setMinimumWidth(0);
    kpi_vbox->addWidget(export_sar_csv_button_);

    root->addWidget(kpi_group);
    root->addStretch(1);

    connect(gt_pick_map_button_, &QPushButton::toggled, this, [this](bool checked) {
        emit gtPickModeRequested(checked);
    });

    connect(gt_add_button_, &QPushButton::clicked, this, [this]() {
        addGroundTruthFromForm();
    });

    connect(gt_remove_button_, &QPushButton::clicked, this, [this]() {
        removeSelectedGroundTruth();
    });

    connect(show_gt_errors_check_, &QCheckBox::toggled, this, [this](bool checked) {
        emit showGroundTruthErrorsToggled(checked);
    });

    connect(export_sar_csv_button_, &QPushButton::clicked, this, [this]() {
        handleExportCsvClicked();
    });

    return wrapInVerticalScrollArea(content, this);
}

void SarPanel::connectStoreSignals() {
    if (store_.isNull()) {
        return;
    }

    connect(store_, &SarDetectionStore::targetAdded, this, [this](const SarTarget&) {
        refreshTargetsTable();
        refreshKpiSummary();
    });
    connect(store_, &SarDetectionStore::targetUpdated, this, [this](const SarTarget&) {
        refreshTargetsTable();
        refreshKpiSummary();
    });
    connect(store_, &SarDetectionStore::detectionAdded, this, [this](const SarDetectionRecord&) {
        refreshTargetsTable();
        refreshServerStatus();
        refreshKpiSummary();
    });
    connect(store_, &SarDetectionStore::piHealthLogged, this, [this](const sar::msg::PiHealth& health) {
        updatePiHealthDisplay(health);
        refreshKpiSummary();
    });
    connect(store_, &SarDetectionStore::groundTruthChanged, this, [this]() {
        refreshGroundTruthTable();
        refreshKpiSummary();
    });
}

void SarPanel::connectBridgeSignals() {
    if (bridge_.isNull()) {
        return;
    }

    connect(bridge_, &SarBridgeServer::clientConnected, this, [this](const QString&) {
        refreshServerStatus();
    });
    connect(bridge_, &SarBridgeServer::clientDisconnected, this, [this]() {
        refreshServerStatus();
    });
    connect(bridge_, &SarBridgeServer::piHealthReceived, this, [this](const sar::msg::PiHealth& health) {
        updatePiHealthDisplay(health);
        refreshServerStatus();
    });
    connect(bridge_, &SarBridgeServer::visionCommandAcked, this,
            [this](const QString& cmd_id, bool accepted, const QString& message) {
                const QString status = accepted ? QStringLiteral("ONAYLANDI")
                                                : QStringLiteral("REDDEDİLDİ");
                const QString msg_text = message.trimmed().isEmpty() ? QStringLiteral("-") : message.trimmed();
                vision_cmd_feedback_label_->setText(
                    QStringLiteral("%1 [%2]: %3").arg(status, cmd_id.left(8), msg_text));
            });
    connect(bridge_, &SarBridgeServer::protocolError, this,
            [this](const QString& code, const QString& message) {
                vision_cmd_feedback_label_->setText(
                    QStringLiteral("Protokol Hatası [%1]: %2").arg(code, message));
            });
}

void SarPanel::refreshAll() {
    if (!store_.isNull()) {
        const QSignalBlocker blocker(dedup_radius_spin_);
        dedup_radius_spin_->setValue(store_->deduplicationRadiusMeters());
    }
    refreshTargetsTable();
    refreshServerStatus();
    refreshPiHealthFromStore();
    refreshGroundTruthTable();
    refreshKpiSummary();
}

void SarPanel::selectTarget(std::uint32_t target_id) {
    selected_target_id_ = target_id;
    suppress_target_selected_signal_ = true;

    int matched_row = -1;
    for (int row = 0; row < targets_table_->rowCount(); ++row) {
        const QTableWidgetItem* id_item = targets_table_->item(row, 0);
        if (id_item != nullptr && id_item->data(Qt::UserRole).toUInt() == target_id) {
            matched_row = row;
            break;
        }
    }

    if (matched_row >= 0) {
        targets_table_->selectRow(matched_row);
        targets_table_->scrollToItem(targets_table_->item(matched_row, 0));
    } else {
        targets_table_->clearSelection();
    }

    suppress_target_selected_signal_ = false;
    updateTargetActionButtons();
}

void SarPanel::setPickedGroundTruthLocation(double lat_deg, double lon_deg) {
    if (std::isfinite(lat_deg)) {
        gt_lat_spin_->setValue(std::clamp(lat_deg, -90.0, 90.0));
    }
    if (std::isfinite(lon_deg)) {
        gt_lon_spin_->setValue(std::clamp(lon_deg, -180.0, 180.0));
    }
    setGtPickActive(false);
}

void SarPanel::setGtPickActive(bool active) {
    const QSignalBlocker blocker(gt_pick_map_button_);
    gt_pick_map_button_->setChecked(active);
}

void SarPanel::syncServerStatus(bool listening,
                                quint16 port,
                                const QString& status_text,
                                const char* badge_role) {
    if (port > 0) {
        const QSignalBlocker blocker(server_port_spin_);
        server_port_spin_->setValue(static_cast<int>(port));
    }
    if (listening) {
        server_toggle_button_->setText(QStringLiteral("Durdur"));
        setButtonRole(server_toggle_button_, "danger");
    } else {
        server_toggle_button_->setText(QStringLiteral("Başlat"));
        setButtonRole(server_toggle_button_, "primary");
    }

    const char* safe_role = (badge_role != nullptr) ? badge_role : "muted";
    setBadgeVisual(server_status_badge_, status_text, safe_role);

    if (!bridge_.isNull() && bridge_->isListening()) {
        if (bridge_->hasClient()) {
            QString peer_text = QStringLiteral("İstemci: %1").arg(bridge_->peerAddressString());
            if (const auto offset = bridge_->estimatedClockOffsetMs(); offset.has_value()) {
                peer_text += QStringLiteral(" | Ofset: %1 ms").arg(*offset);
            }
            peer_label_->setText(peer_text);
        } else {
            peer_label_->setText(
                QStringLiteral("Pi 5 bağlantısı bekleniyor (:%1)").arg(bridge_->serverPort()));
        }
    } else if (!listening && QLatin1StringView(safe_role) != QLatin1StringView("danger")) {
        peer_label_->setText(QStringLiteral("Sunucu kapalı"));
    }
}

bool SarPanel::exportCsvToDirectory(const QString& dir_path, QString* error_out) {
    if (store_.isNull() || !store_->isOpen()) {
        if (error_out != nullptr) {
            *error_out = QStringLiteral("SAR tespit veritabanı açık değil.");
        }
        return false;
    }
    return store_->exportExperimentCsvBundle(dir_path, error_out);
}

void SarPanel::refreshTargetsTable() {
    const std::optional<std::uint32_t> target_to_restore =
        selectedTargetIdFromTable().has_value() ? selectedTargetIdFromTable() : selected_target_id_;

    const QSignalBlocker blocker(targets_table_);
    targets_table_->setRowCount(0);

    if (store_.isNull() || !store_->isOpen()) {
        updateTargetActionButtons();
        return;
    }

    const QList<SarTarget> all_targets = store_->targets();
    const QList<SarDetectionRecord> all_dets = store_->allDetections();
    QHash<QString, qint64> latency_by_uuid;
    latency_by_uuid.reserve(all_dets.size());
    for (const SarDetectionRecord& det : all_dets) {
        latency_by_uuid.insert(det.event_uuid, det.latency_ms);
    }

    const int filter_status = filter_combo_->currentData().toInt();
    int restore_row = -1;

    for (const SarTarget& target : all_targets) {
        if (filter_status >= 0 && static_cast<int>(target.operator_status) != filter_status) {
            continue;
        }

        const int row = targets_table_->rowCount();
        targets_table_->insertRow(row);

        auto* id_item = makeReadOnlyCell(QStringLiteral("#%1").arg(target.target_id),
                                         Qt::AlignVCenter | Qt::AlignCenter);
        id_item->setData(Qt::UserRole, QVariant::fromValue(target.target_id));

        auto* status_item = makeReadOnlyCell(labelForOperatorStatus(target.operator_status));
        if (target.operator_status == OperatorStatus::Pending) {
            status_item->setForeground(QColor(QString::fromLatin1(kBadgeRed)));
        } else if (target.operator_status == OperatorStatus::FalsePositive) {
            status_item->setForeground(QColor(QString::fromLatin1(kTextMuted)));
        }

        const int conf_pct = std::clamp(
            static_cast<int>(std::llround(sanitizeFinite(target.best_confidence, 0.0) * 100.0)),
            0, 100);
        auto* conf_item = makeReadOnlyCell(QStringLiteral("%%1").arg(conf_pct),
                                           Qt::AlignVCenter | Qt::AlignRight);

        const auto lat_it = latency_by_uuid.constFind(target.best_event_uuid);
        const QString latency_text = (lat_it != latency_by_uuid.constEnd())
                                         ? QStringLiteral("%1 ms").arg(lat_it.value())
                                         : QStringLiteral("-");
        auto* latency_item = makeReadOnlyCell(latency_text, Qt::AlignVCenter | Qt::AlignRight);

        auto* obs_item = makeReadOnlyCell(QString::number(target.observation_count),
                                          Qt::AlignVCenter | Qt::AlignRight);

        auto* vlm_item = makeReadOnlyCell(shortLabelForVlmStatus(target.vlm_status));
        if (target.has_vlm_assessment) {
            if (target.vlm_assessment.triyaj == "kirmizi") {
                vlm_item->setText(QStringLiteral("ACİL (Kırmızı)"));
                vlm_item->setForeground(QColor(QStringLiteral("#E05252")));
            } else if (target.vlm_assessment.triyaj == "sari") {
                vlm_item->setText(QStringLiteral("GECİK. (Sarı)"));
                vlm_item->setForeground(QColor(QStringLiteral("#E5B33A")));
            } else if (target.vlm_assessment.triyaj == "yesil") {
                vlm_item->setText(QStringLiteral("BEKLE. (Yeşil)"));
                vlm_item->setForeground(QColor(QStringLiteral("#4EBA78")));
            }
        }

        auto* coords_item = makeReadOnlyCell(
            QStringLiteral("%1, %2")
                .arg(sanitizeFinite(target.lat_deg, 0.0), 0, 'f', 6)
                .arg(sanitizeFinite(target.lon_deg, 0.0), 0, 'f', 6));

        targets_table_->setItem(row, 0, id_item);
        targets_table_->setItem(row, 1, status_item);
        targets_table_->setItem(row, 2, conf_item);
        targets_table_->setItem(row, 3, latency_item);
        targets_table_->setItem(row, 4, obs_item);
        targets_table_->setItem(row, 5, vlm_item);
        targets_table_->setItem(row, 6, coords_item);

        if (target_to_restore.has_value() && target.target_id == *target_to_restore) {
            restore_row = row;
        }
    }

    if (restore_row >= 0) {
        targets_table_->selectRow(restore_row);
    }
    updateTargetActionButtons();
}

void SarPanel::refreshServerStatus() {
    if (bridge_.isNull()) {
        server_toggle_button_->setEnabled(false);
        setBadgeVisual(server_status_badge_, QStringLiteral("KÖPRÜ YOK"), "muted");
        peer_label_->setText(QStringLiteral("TCP köprü nesnesi bağlı değil"));
        return;
    }

    server_toggle_button_->setEnabled(true);
    if (!bridge_->isListening()) {
        if (server_status_badge_->property("badge").toString() == QStringLiteral("danger")) {
            // Preserve explicit "PORT MEŞGUL" failure badge until next start attempt
            server_toggle_button_->setText(QStringLiteral("Başlat"));
            setButtonRole(server_toggle_button_, "primary");
            return;
        }
        syncServerStatus(false, static_cast<quint16>(server_port_spin_->value()),
                         QStringLiteral("DURDURULDU"), "muted");
        return;
    }

    const quint16 port = bridge_->serverPort();
    if (bridge_->hasClient()) {
        syncServerStatus(true, port, QStringLiteral("BAĞLI / DİNLİYOR"), "success");
    } else {
        syncServerStatus(true, port, QStringLiteral("DİNLİYOR :%1").arg(port), "info");
    }
}

void SarPanel::refreshPiHealthFromStore() {
    if (store_.isNull() || !store_->isOpen()) {
        return;
    }
    if (const auto latest = store_->latestPiHealth()) {
        updatePiHealthDisplay(*latest);
    }
}

void SarPanel::updatePiHealthDisplay(const sar::msg::PiHealth& health) {
    health_fps_value_->setText(
        QStringLiteral("%1 FPS").arg(sanitizeFinite(health.fps, 0.0), 0, 'f', 1));
    health_cpu_temp_value_->setText(
        QStringLiteral("%1 °C").arg(sanitizeFinite(health.cpu_temp_c, 0.0), 0, 'f', 1));
    health_cpu_load_value_->setText(
        QStringLiteral("%1 %").arg(sanitizeFinite(health.cpu_load_pct, 0.0), 0, 'f', 0));
    health_mem_value_->setText(
        QStringLiteral("%1 %").arg(sanitizeFinite(health.mem_pct, 0.0), 0, 'f', 1));
    health_unsynced_value_->setText(QString::number(health.unsynced_count));
    health_rssi_value_->setText(QStringLiteral("%1 dBm").arg(health.wifi_rssi_dbm));

    setBadgeVisual(health_camera_badge_,
                   health.camera_ok ? QStringLiteral("KAMERA: OK") : QStringLiteral("KAMERA: HATA"),
                   health.camera_ok ? "success" : "danger");
    setBadgeVisual(health_mavlink_badge_,
                   health.mavlink_ok ? QStringLiteral("MAVLINK: OK") : QStringLiteral("MAVLINK: YOK"),
                   health.mavlink_ok ? "success" : "danger");

    const QString model = QString::fromStdString(health.active_model).trimmed();
    health_model_value_->setText(model.isEmpty() ? QStringLiteral("--") : model);
}

void SarPanel::refreshGroundTruthTable() {
    const std::optional<qint64> prev_gt_id = selectedGroundTruthIdFromTable();

    const QSignalBlocker blocker(gt_table_);
    gt_table_->setRowCount(0);

    if (store_.isNull() || !store_->isOpen()) {
        return;
    }

    int restore_row = -1;
    for (const GroundTruthPoint& gt : store_->groundTruthPoints()) {
        const int row = gt_table_->rowCount();
        gt_table_->insertRow(row);

        auto* id_item = makeReadOnlyCell(QString::number(gt.gt_id),
                                         Qt::AlignVCenter | Qt::AlignCenter);
        id_item->setData(Qt::UserRole, QVariant::fromValue(gt.gt_id));

        auto* label_item = makeReadOnlyCell(gt.label);
        auto* lat_item = makeReadOnlyCell(
            QString::number(sanitizeFinite(gt.lat_deg, 0.0), 'f', 6),
            Qt::AlignVCenter | Qt::AlignRight);
        auto* lon_item = makeReadOnlyCell(
            QString::number(sanitizeFinite(gt.lon_deg, 0.0), 'f', 6),
            Qt::AlignVCenter | Qt::AlignRight);

        gt_table_->setItem(row, 0, id_item);
        gt_table_->setItem(row, 1, label_item);
        gt_table_->setItem(row, 2, lat_item);
        gt_table_->setItem(row, 3, lon_item);

        if (prev_gt_id.has_value() && gt.gt_id == *prev_gt_id) {
            restore_row = row;
        }
    }

    if (restore_row >= 0) {
        gt_table_->selectRow(restore_row);
    }
}

void SarPanel::refreshKpiSummary() {
    if (store_.isNull() || !store_->isOpen()) {
        kpi_detections_value_->setText(QStringLiteral("0"));
        kpi_targets_value_->setText(QStringLiteral("0"));
        kpi_dup_ratio_value_->setText(QStringLiteral("0.0 %"));
        kpi_latency_value_->setText(QStringLiteral("0 ms"));
        kpi_fps_value_->setText(QStringLiteral("0.0 FPS"));
        kpi_pos_error_value_->setText(QStringLiteral("-- m (N=0)"));
        return;
    }

    const SarExperimentMetrics m = store_->computeMetrics();
    kpi_detections_value_->setText(QString::number(m.total_detections));
    kpi_targets_value_->setText(QStringLiteral("%1 (%2 O / %3 B / %4 Y)")
                                    .arg(m.total_targets)
                                    .arg(m.confirmed_targets)
                                    .arg(m.pending_targets)
                                    .arg(m.false_positive_targets));
    kpi_dup_ratio_value_->setText(
        QStringLiteral("%1 %").arg(sanitizeFinite(m.duplicate_pin_ratio_pct, 0.0), 0, 'f', 1));
    kpi_latency_value_->setText(
        QStringLiteral("%1 ms (maks %2)")
            .arg(sanitizeFinite(m.mean_latency_ms, 0.0), 0, 'f', 0)
            .arg(sanitizeFinite(m.max_latency_ms, 0.0), 0, 'f', 0));
    kpi_fps_value_->setText(
        QStringLiteral("%1 FPS").arg(sanitizeFinite(m.mean_pi_fps, 0.0), 0, 'f', 1));

    if (m.gt_matched_count > 0) {
        kpi_pos_error_value_->setText(
            QStringLiteral("%1 ± %2 m (N=%3)")
                .arg(sanitizeFinite(m.mean_pos_error_m, 0.0), 0, 'f', 2)
                .arg(sanitizeFinite(m.stddev_pos_error_m, 0.0), 0, 'f', 2)
                .arg(m.gt_matched_count));
    } else {
        kpi_pos_error_value_->setText(QStringLiteral("-- m (N=0)"));
    }
}

void SarPanel::updateTargetActionButtons() {
    const bool has_selection = selectedTargetIdFromTable().has_value();
    open_popup_button_->setEnabled(has_selection);
    focus_target_button_->setEnabled(has_selection);
}

std::optional<std::uint32_t> SarPanel::selectedTargetIdFromTable() const {
    const auto role_data = selectedRowUserRole(targets_table_);
    if (!role_data.has_value()) {
        return std::nullopt;
    }
    bool ok = false;
    const std::uint32_t target_id = role_data->toUInt(&ok);
    if (!ok || target_id == 0) {
        return std::nullopt;
    }
    return target_id;
}

std::optional<qint64> SarPanel::selectedGroundTruthIdFromTable() const {
    const auto role_data = selectedRowUserRole(gt_table_);
    if (!role_data.has_value()) {
        return std::nullopt;
    }
    bool ok = false;
    const qint64 gt_id = role_data->toLongLong(&ok);
    if (!ok || gt_id <= 0) {
        return std::nullopt;
    }
    return gt_id;
}

void SarPanel::sendVisionCommand(sar::msg::VisionCmdAction action, const QJsonObject& params) {
    const QString action_str = qStringFromView(sar::msg::visionCmdActionToString(action));
    if (bridge_.isNull() || !bridge_->hasClient()) {
        vision_cmd_feedback_label_->setText(
            QStringLiteral("%1 gönderilemedi: Pi 5 bağlı değil.").arg(action_str));
        return;
    }

    const QString params_json = QString::fromUtf8(
        QJsonDocument(params).toJson(QJsonDocument::Compact));
    const QString cmd_id = bridge_->sendVisionCommand(action, params_json);
    if (cmd_id.isEmpty()) {
        vision_cmd_feedback_label_->setText(
            QStringLiteral("%1 gönderilemedi (geçersiz parametre veya soket hatası).")
                .arg(action_str));
        return;
    }

    vision_cmd_feedback_label_->setText(
        QStringLiteral("Gönderildi: %1 [%2]").arg(action_str, cmd_id.left(8)));
}

void SarPanel::toggleServerListening() {
    if (bridge_.isNull()) {
        return;
    }

    if (bridge_->isListening()) {
        const quint16 port = static_cast<quint16>(server_port_spin_->value());
        bridge_->stop();
        syncServerStatus(false, port, QStringLiteral("DURDURULDU"), "muted");
        emit serverStateChanged(false, port);
        return;
    }

    const quint16 requested_port = static_cast<quint16>(server_port_spin_->value());
    QString error;
    if (bridge_->start(QHostAddress::AnyIPv4, requested_port, &error)) {
        const quint16 active_port = bridge_->serverPort();
        syncServerStatus(true, active_port,
                         QStringLiteral("DİNLİYOR :%1").arg(active_port), "info");
        emit serverStateChanged(true, active_port);
    } else {
        syncServerStatus(false, requested_port, QStringLiteral("PORT MEŞGUL"), "danger");
        peer_label_->setText(
            error.trimmed().isEmpty() ? QStringLiteral("Port dinlenemedi") : error.trimmed());
        emit serverStateChanged(false, requested_port);
    }
}

void SarPanel::addGroundTruthFromForm() {
    if (store_.isNull() || !store_->isOpen()) {
        return;
    }

    QString label = gt_label_edit_->text().trimmed();
    if (label.isEmpty()) {
        label = QStringLiteral("GT-%1").arg(gt_table_->rowCount() + 1);
    }

    const qint64 inserted = store_->addGroundTruth(
        label, gt_lat_spin_->value(), gt_lon_spin_->value());
    if (inserted > 0) {
        gt_label_edit_->clear();
    }
}

void SarPanel::removeSelectedGroundTruth() {
    if (store_.isNull() || !store_->isOpen()) {
        return;
    }
    const auto gt_id_opt = selectedGroundTruthIdFromTable();
    if (!gt_id_opt.has_value()) {
        return;
    }
    (void)store_->removeGroundTruth(*gt_id_opt);
}

void SarPanel::handleExportCsvClicked() {
    const QString dir = QFileDialog::getExistingDirectory(
        this, QStringLiteral("SAR Deney CSV Klasörü Seç"));
    if (dir.isEmpty()) {
        return;
    }

    QString err;
    if (exportCsvToDirectory(dir, &err)) {
        QMessageBox::information(
            this,
            QStringLiteral("CSV Dışa Aktarım"),
            QStringLiteral("SAR deney CSV dosyaları kaydedildi:\n%1").arg(dir));
    } else {
        QMessageBox::warning(
            this,
            QStringLiteral("CSV Dışa Aktarım Hatası"),
            err.isEmpty() ? QStringLiteral("CSV dosyaları yazılamadı.") : err);
    }
}

} // namespace sar::gcs
