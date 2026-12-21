#include "ui/pin_popup_dialog.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

#include <QClipboard>
#include <QColor>
#include <QComboBox>
#include <QFont>
#include <QFontMetricsF>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QRect>
#include <QRectF>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStyle>
#include <QVBoxLayout>

#include "sar_protocol/types.hpp"
#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

constexpr double kRoiContextPaddingRatio = 0.35;
constexpr char kVlmDisclaimerText[] =
    "Otomatik durum betimlemesi (tıbbi tanı değildir — nihai karar sahadaki ekibindir).";

[[nodiscard]] double sanitizeFinite(double value, double fallback = 0.0) noexcept {
    return std::isfinite(value) ? value : fallback;
}

void setBadgeVisual(QLabel* label, const QString& text, const char* role) {
    if (label == nullptr) {
        return;
    }
    label->setText(text);
    label->setProperty("badge", QString::fromLatin1(role));
    if (label->style() != nullptr) {
        label->style()->unpolish(label);
        label->style()->polish(label);
    }
}

[[nodiscard]] const char* badgeRoleForVlmStatus(VlmStatus status) noexcept {
    switch (status) {
        case VlmStatus::NotRun:      return "muted";
        case VlmStatus::Queued:      return "info";
        case VlmStatus::Running:     return "warning";
        case VlmStatus::Completed:   return "success";
        case VlmStatus::Failed:      return "danger";
        case VlmStatus::Unavailable: return "muted";
    }
    return "muted";
}

[[nodiscard]] QString labelForVlmStatus(VlmStatus status) {
    switch (status) {
        case VlmStatus::NotRun:      return QStringLiteral("ÇALIŞTIRILMADI");
        case VlmStatus::Queued:      return QStringLiteral("KUYRUKTA");
        case VlmStatus::Running:     return QStringLiteral("ANALİZ EDİLİYOR");
        case VlmStatus::Completed:   return QStringLiteral("TAMAMLANDI");
        case VlmStatus::Failed:      return QStringLiteral("BAŞARISIZ");
        case VlmStatus::Unavailable: return QStringLiteral("KULLANILAMIYOR");
    }
    return QStringLiteral("ÇALIŞTIRILMADI");
}

[[nodiscard]] QString valueOrDash(const std::string& raw) {
    const QString text = QString::fromStdString(raw).trimmed();
    return text.isEmpty() ? QStringLiteral("-") : text;
}

[[nodiscard]] QImage ensureDrawableFormat(QImage img) {
    if (img.format() != QImage::Format_ARGB32 && img.format() != QImage::Format_RGB32) {
        return img.convertToFormat(QImage::Format_ARGB32);
    }
    return img;
}

void drawBboxOverlay(QImage& canvas, const QRectF& box, const QString& caption) {
    if (box.width() <= 0.0 || box.height() <= 0.0) {
        return;
    }

    QPainter painter(&canvas);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    const QColor alert_red(QString::fromLatin1(kBadgeRed));
    painter.setPen(QPen(alert_red, 2.0));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(box);

    if (!caption.isEmpty()) {
        QFont font(QStringLiteral("Cascadia Mono"));
        font.setStyleHint(QFont::Monospace);
        font.setFamilies({QStringLiteral("Cascadia Mono"),
                          QStringLiteral("Consolas"),
                          QStringLiteral("monospace")});
        font.setPixelSize(11);
        font.setBold(true);
        painter.setFont(font);

        const QFontMetricsF fm(font);
        const double cap_w = std::max(34.0, fm.horizontalAdvance(caption) + 10.0);
        const double cap_h = 18.0;
        const double cap_x = std::clamp(box.left(), 0.0, std::max(0.0, canvas.width() - cap_w));
        const double cap_y = (box.top() >= cap_h + 2.0)
                                 ? (box.top() - cap_h - 1.0)
                                 : std::min(box.top() + 1.0, std::max(0.0, canvas.height() - cap_h));
        const QRectF cap_rect(cap_x, cap_y, cap_w, cap_h);

        painter.setPen(QPen(alert_red, 1.0));
        painter.setBrush(QColor(14, 14, 14, 232));
        painter.drawRect(cap_rect);

        painter.setPen(QColor(QStringLiteral("#FFFFFF")));
        painter.drawText(cap_rect, Qt::AlignCenter, caption);
    }
}

} // namespace

PinPopupDialog::PinPopupDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("SAR Tespit İnceleme"));
    setMinimumSize(820, 560);

    auto* root = new QHBoxLayout(this);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(12);

    // -------------------------------------------------------------------------
    // Left Column: Visual Inspection (Full JPEG + bbox_norm & GCS ROI Crop)
    // -------------------------------------------------------------------------
    auto* left_col = new QVBoxLayout();
    left_col->setSpacing(8);

    auto* obs_row = new QHBoxLayout();
    obs_row->setSpacing(6);
    auto* obs_title = new QLabel(QStringLiteral("Gözlem:"), this);
    obs_title->setProperty("muted", true);
    observation_combo_ = new QComboBox(this);
    observation_combo_->setObjectName(QStringLiteral("observationCombo"));
    obs_row->addWidget(obs_title);
    obs_row->addWidget(observation_combo_, 1);
    left_col->addLayout(obs_row);

    auto* full_group = new QGroupBox(QStringLiteral("Tam Kare (Pi 5 JPEG + BBox)"), this);
    auto* full_layout = new QVBoxLayout(full_group);
    full_layout->setContentsMargins(8, 8, 8, 8);
    full_image_label_ = new QLabel(QStringLiteral("Görüntü yok"), full_group);
    full_image_label_->setObjectName(QStringLiteral("fullImageLabel"));
    full_image_label_->setAlignment(Qt::AlignCenter);
    full_image_label_->setWordWrap(true);
    full_image_label_->setMinimumSize(380, 230);
    full_image_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    full_image_label_->setStyleSheet(QStringLiteral(
        "background-color: #0E0E0E; border: 1px solid #2E2E2E; color: #8A8A8A;"));
    full_layout->addWidget(full_image_label_);
    left_col->addWidget(full_group, 3);

    auto* roi_group = new QGroupBox(QStringLiteral("ROI Yakınlaştırma (YKİ Kırpması +%35 Bağlam)"), this);
    auto* roi_layout = new QVBoxLayout(roi_group);
    roi_layout->setContentsMargins(8, 8, 8, 8);
    roi_image_label_ = new QLabel(QStringLiteral("ROI önizleme yok"), roi_group);
    roi_image_label_->setObjectName(QStringLiteral("roiImageLabel"));
    roi_image_label_->setAlignment(Qt::AlignCenter);
    roi_image_label_->setWordWrap(true);
    roi_image_label_->setMinimumSize(380, 175);
    roi_image_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    roi_image_label_->setStyleSheet(QStringLiteral(
        "background-color: #0E0E0E; border: 1px solid #2E2E2E; color: #8A8A8A;"));
    roi_layout->addWidget(roi_image_label_);
    left_col->addWidget(roi_group, 2);

    root->addLayout(left_col, 11);

    // -------------------------------------------------------------------------
    // Right Column: Telemetry, Operator Verification & Phase 3 VLM Slot
    // -------------------------------------------------------------------------
    auto* right_col = new QVBoxLayout();
    right_col->setSpacing(8);

    // 1. Location & Telemetry Card
    auto* meta_card = new QFrame(this);
    meta_card->setProperty("card", true);
    auto* meta_vbox = new QVBoxLayout(meta_card);
    meta_vbox->setContentsMargins(10, 10, 10, 10);
    meta_vbox->setSpacing(6);

    auto* title_row = new QHBoxLayout();
    title_row->setSpacing(8);
    target_title_label_ = new QLabel(QStringLiteral("#-"), meta_card);
    target_title_label_->setObjectName(QStringLiteral("targetTitleLabel"));
    target_title_label_->setProperty("tabular", true);
    QFont title_font = target_title_label_->font();
    title_font.setPixelSize(15);
    title_font.setBold(true);
    target_title_label_->setFont(title_font);

    operator_status_badge_ = new QLabel(QStringLiteral("BEKLEMEDE"), meta_card);
    operator_status_badge_->setObjectName(QStringLiteral("operatorStatusBadge"));
    setBadgeVisual(operator_status_badge_, QStringLiteral("BEKLEMEDE"), "danger");

    title_row->addWidget(target_title_label_);
    title_row->addStretch(1);
    title_row->addWidget(operator_status_badge_);
    meta_vbox->addLayout(title_row);

    auto* coords_row = new QHBoxLayout();
    coords_row->setSpacing(6);
    coords_label_ = new QLabel(QStringLiteral("0.000000, 0.000000"), meta_card);
    coords_label_->setObjectName(QStringLiteral("coordsLabel"));
    coords_label_->setProperty("tabular", true);
    copy_coords_button_ = new QPushButton(QStringLiteral("Koordinatı Kopyala"), meta_card);
    copy_coords_button_->setObjectName(QStringLiteral("copyCoordsButton"));
    coords_row->addWidget(coords_label_, 1);
    coords_row->addWidget(copy_coords_button_);
    meta_vbox->addLayout(coords_row);

    auto* meta_form = new QFormLayout();
    meta_form->setContentsMargins(0, 2, 0, 0);
    meta_form->setSpacing(4);

    geo_source_label_ = new QLabel(QStringLiteral("-"), meta_card);
    geo_source_label_->setObjectName(QStringLiteral("geoSourceLabel"));
    geo_source_label_->setProperty("tabular", true);

    latency_label_ = new QLabel(QStringLiteral("-"), meta_card);
    latency_label_->setObjectName(QStringLiteral("latencyLabel"));
    latency_label_->setProperty("tabular", true);

    model_label_ = new QLabel(QStringLiteral("-"), meta_card);
    model_label_->setObjectName(QStringLiteral("modelLabel"));
    model_label_->setProperty("tabular", true);

    vehicle_pose_label_ = new QLabel(QStringLiteral("-"), meta_card);
    vehicle_pose_label_->setObjectName(QStringLiteral("vehiclePoseLabel"));
    vehicle_pose_label_->setProperty("tabular", true);

    camera_mount_label_ = new QLabel(QStringLiteral("-"), meta_card);
    camera_mount_label_->setObjectName(QStringLiteral("cameraMountLabel"));
    camera_mount_label_->setProperty("tabular", true);

    meta_form->addRow(QStringLiteral("Konum Kaynağı:"), geo_source_label_);
    meta_form->addRow(QStringLiteral("Gecikme:"), latency_label_);
    meta_form->addRow(QStringLiteral("Model:"), model_label_);
    meta_form->addRow(QStringLiteral("İHA Tutumu:"), vehicle_pose_label_);
    meta_form->addRow(QStringLiteral("Kamera Montajı:"), camera_mount_label_);
    meta_vbox->addLayout(meta_form);
    right_col->addWidget(meta_card);

    // 2. Operator Verification Group
    auto* verify_group = new QGroupBox(QStringLiteral("Operatör Doğrulama"), this);
    auto* verify_vbox = new QVBoxLayout(verify_group);
    verify_vbox->setContentsMargins(8, 8, 8, 8);
    verify_vbox->setSpacing(6);

    note_edit_ = new QLineEdit(verify_group);
    note_edit_->setObjectName(QStringLiteral("operatorNoteEdit"));
    note_edit_->setPlaceholderText(QStringLiteral("Operatör doğrulama notu..."));
    verify_vbox->addWidget(note_edit_);

    auto* verify_btn_row = new QHBoxLayout();
    verify_btn_row->setSpacing(6);
    confirm_button_ = new QPushButton(QStringLiteral("Onayla"), verify_group);
    confirm_button_->setObjectName(QStringLiteral("confirmButton"));
    confirm_button_->setProperty("role", QStringLiteral("primary"));

    false_positive_button_ = new QPushButton(QStringLiteral("Yanlış Alarm"), verify_group);
    false_positive_button_->setObjectName(QStringLiteral("falsePositiveButton"));
    false_positive_button_->setProperty("role", QStringLiteral("danger"));

    pending_button_ = new QPushButton(QStringLiteral("Beklemede"), verify_group);
    pending_button_->setObjectName(QStringLiteral("pendingButton"));

    focus_map_button_ = new QPushButton(QStringLiteral("Haritada Odakla"), verify_group);
    focus_map_button_->setObjectName(QStringLiteral("focusMapButton"));

    verify_btn_row->addWidget(confirm_button_);
    verify_btn_row->addWidget(false_positive_button_);
    verify_btn_row->addWidget(pending_button_);
    verify_btn_row->addWidget(focus_map_button_);
    verify_vbox->addLayout(verify_btn_row);
    right_col->addWidget(verify_group);

    // 3. Gemma 4 E4B Decision Support (Phase 3 Slot)
    auto* vlm_group = new QGroupBox(QStringLiteral("Gemma 4 E4B Karar Destek"), this);
    auto* vlm_vbox = new QVBoxLayout(vlm_group);
    vlm_vbox->setContentsMargins(8, 8, 8, 8);
    vlm_vbox->setSpacing(6);

    auto* vlm_header = new QHBoxLayout();
    vlm_header->setSpacing(6);
    auto* vlm_state_caption = new QLabel(QStringLiteral("Durum:"), vlm_group);
    vlm_state_caption->setProperty("muted", true);
    vlm_status_badge_ = new QLabel(QStringLiteral("ÇALIŞTIRILMADI"), vlm_group);
    vlm_status_badge_->setObjectName(QStringLiteral("vlmStatusBadge"));
    setBadgeVisual(vlm_status_badge_, QStringLiteral("ÇALIŞTIRILMADI"), "muted");

    request_vlm_button_ = new QPushButton(QStringLiteral("VLM Analizi İste (Gemma 4)"), vlm_group);
    request_vlm_button_->setObjectName(QStringLiteral("requestVlmButton"));
    request_vlm_button_->setEnabled(false);

    vlm_header->addWidget(vlm_state_caption);
    vlm_header->addWidget(vlm_status_badge_);
    vlm_header->addStretch(1);
    vlm_header->addWidget(request_vlm_button_);
    vlm_vbox->addLayout(vlm_header);

    auto* vlm_form = new QFormLayout();
    vlm_form->setContentsMargins(0, 2, 0, 2);
    vlm_form->setSpacing(4);

    vlm_position_value_ = new QLabel(QStringLiteral("-"), vlm_group);
    vlm_position_value_->setObjectName(QStringLiteral("vlmPositionValue"));
    vlm_position_value_->setWordWrap(true);

    vlm_movement_value_ = new QLabel(QStringLiteral("-"), vlm_group);
    vlm_movement_value_->setObjectName(QStringLiteral("vlmMovementValue"));
    vlm_movement_value_->setWordWrap(true);

    vlm_injury_value_ = new QLabel(QStringLiteral("-"), vlm_group);
    vlm_injury_value_->setObjectName(QStringLiteral("vlmInjuryValue"));
    vlm_injury_value_->setWordWrap(true);

    vlm_environment_value_ = new QLabel(QStringLiteral("-"), vlm_group);
    vlm_environment_value_->setObjectName(QStringLiteral("vlmEnvironmentValue"));
    vlm_environment_value_->setWordWrap(true);

    vlm_triage_badge_ = new QLabel(QStringLiteral("BELİRSİZ"), vlm_group);
    vlm_triage_badge_->setObjectName(QStringLiteral("vlmTriageBadge"));
    vlm_triage_badge_->setAlignment(Qt::AlignCenter);
    vlm_triage_badge_->setStyleSheet(QStringLiteral(
        "background-color: #2C3036; color: #CBD2DB; border: 1px solid #4A505A; padding: 2px 8px; font-weight: bold;"));

    vlm_risk_value_ = new QLabel(QStringLiteral("-"), vlm_group);
    vlm_risk_value_->setObjectName(QStringLiteral("vlmRiskValue"));
    vlm_risk_value_->setWordWrap(true);

    vlm_summary_value_ = new QLabel(QStringLiteral("Veri bekleniyor"), vlm_group);
    vlm_summary_value_->setObjectName(QStringLiteral("vlmSummaryValue"));
    vlm_summary_value_->setWordWrap(true);

    vlm_form->addRow(QStringLiteral("Triyaj Önceliği:"), vlm_triage_badge_);
    vlm_form->addRow(QStringLiteral("Risk Analizi:"), vlm_risk_value_);
    vlm_form->addRow(QStringLiteral("Pozisyon:"), vlm_position_value_);
    vlm_form->addRow(QStringLiteral("Hareket İpucu:"), vlm_movement_value_);
    vlm_form->addRow(QStringLiteral("Görünür Yaralanma:"), vlm_injury_value_);
    vlm_form->addRow(QStringLiteral("Çevre / Enkaz:"), vlm_environment_value_);
    vlm_form->addRow(QStringLiteral("Özet:"), vlm_summary_value_);
    vlm_vbox->addLayout(vlm_form);

    auto* triage_row = new QHBoxLayout();
    triage_row->setSpacing(6);
    auto* triage_lbl = new QLabel(QStringLiteral("Manuel Triyaj:"), vlm_group);
    triage_lbl->setProperty("muted", true);
    triage_override_combo_ = new QComboBox(vlm_group);
    triage_override_combo_->setObjectName(QStringLiteral("triageOverrideCombo"));
    triage_override_combo_->addItem(QStringLiteral("Kırmızı — Acil"), QStringLiteral("kirmizi"));
    triage_override_combo_->addItem(QStringLiteral("Sarı — Geciktirilebilir"), QStringLiteral("sari"));
    triage_override_combo_->addItem(QStringLiteral("Yeşil — Bekleyebilir"), QStringLiteral("yesil"));
    apply_triage_button_ = new QPushButton(QStringLiteral("Triyaj Uygula"), vlm_group);
    apply_triage_button_->setObjectName(QStringLiteral("applyTriageButton"));
    triage_row->addWidget(triage_lbl);
    triage_row->addWidget(triage_override_combo_, 1);
    triage_row->addWidget(apply_triage_button_);
    vlm_vbox->addLayout(triage_row);

    vlm_disclaimer_label_ = new QLabel(QString::fromUtf8(kVlmDisclaimerText), vlm_group);
    vlm_disclaimer_label_->setObjectName(QStringLiteral("vlmDisclaimerLabel"));
    vlm_disclaimer_label_->setWordWrap(true);
    setBadgeVisual(vlm_disclaimer_label_, QString::fromUtf8(kVlmDisclaimerText), "warning");
    vlm_vbox->addWidget(vlm_disclaimer_label_);

    right_col->addWidget(vlm_group, 1);

    root->addLayout(right_col, 10);

    // -------------------------------------------------------------------------
    // Connections
    // -------------------------------------------------------------------------
    connect(observation_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) {
                updateSelectedObservation();
            });

    connect(copy_coords_button_, &QPushButton::clicked, this, [this]() {
        if (QClipboard* clipboard = QGuiApplication::clipboard(); clipboard != nullptr) {
            clipboard->setText(coords_label_->text());
        }
    });

    connect(confirm_button_, &QPushButton::clicked, this, [this]() {
        submitOperatorStatus(OperatorStatus::Confirmed);
    });
    connect(false_positive_button_, &QPushButton::clicked, this, [this]() {
        submitOperatorStatus(OperatorStatus::FalsePositive);
    });
    connect(pending_button_, &QPushButton::clicked, this, [this]() {
        submitOperatorStatus(OperatorStatus::Pending);
    });
    connect(apply_triage_button_, &QPushButton::clicked, this, [this]() {
        if (!has_target_) {
            return;
        }
        const QString code = triage_override_combo_->currentData().toString();
        target_.vlm_assessment.triyaj = code.toStdString();
        target_.vlm_assessment.tibbi_tani_degildir = true;
        target_.has_vlm_assessment = true;
        target_.vlm_status = VlmStatus::Completed;
        updateVlmSection();
        emit triageOverrideSubmitted(target_.target_id, code);
    });

    connect(focus_map_button_, &QPushButton::clicked, this, [this]() {
        if (has_target_) {
            emit focusMapRequested(target_.lat_deg, target_.lon_deg);
        }
    });

    connect(request_vlm_button_, &QPushButton::clicked, this, [this]() {
        const QString uuid = activeEventUuid();
        if (!uuid.isEmpty()) {
            emit vlmAnalysisRequested(uuid);
        }
    });
}

void PinPopupDialog::setTarget(const SarTarget& target, const QList<SarDetectionRecord>& detections) {
    target_ = target;
    detections_ = detections;
    has_target_ = true;

    setWindowTitle(QStringLiteral("SAR Hedef #%1 — Tespit İnceleme").arg(target_.target_id));

    {
        const QSignalBlocker blocker(observation_combo_);
        observation_combo_->clear();

        int best_idx = 0;
        for (qsizetype i = 0; i < detections_.size(); ++i) {
            const SarDetectionRecord& det = detections_.at(i);
            const int conf_pct = std::clamp(
                static_cast<int>(std::llround(sanitizeFinite(det.confidence, 0.0) * 100.0)),
                0,
                100);
            const QString item_text = QStringLiteral("#%1 | Güven %%2 | %3 ms")
                                          .arg(i + 1)
                                          .arg(conf_pct)
                                          .arg(det.latency_ms);
            observation_combo_->addItem(item_text, det.event_uuid);
            if (!target_.best_event_uuid.isEmpty() && det.event_uuid == target_.best_event_uuid) {
                best_idx = static_cast<int>(i);
            }
        }

        if (detections_.isEmpty()) {
            observation_combo_->addItem(QStringLiteral("Gözlem kaydı yok"));
            observation_combo_->setEnabled(false);
        } else {
            observation_combo_->setEnabled(true);
            observation_combo_->setCurrentIndex(best_idx);
        }
    }

    note_edit_->setText(target_.operator_note);
    updateTargetSection();
    updateSelectedObservation();
    updateVlmSection();
}

void PinPopupDialog::setVlmAvailable(bool available) {
    if (request_vlm_button_ == nullptr) {
        return;
    }
    request_vlm_button_->setEnabled(available && has_target_);
    request_vlm_button_->setToolTip(
        available ? QStringLiteral("Seçili tespit görüntüsünü yerel Gemma 4 E4B ile analiz et")
                  : QStringLiteral("Gemma 4 E4B modeli veya llama-server hazır değil (B Planı aktif)"));
}

std::uint32_t PinPopupDialog::targetId() const noexcept {
    return target_.target_id;
}

QString PinPopupDialog::activeEventUuid() const {
    if (!has_target_) {
        return QString();
    }
    const int idx = observation_combo_->currentIndex();
    if (idx >= 0 && idx < detections_.size()) {
        return detections_.at(idx).event_uuid;
    }
    return target_.best_event_uuid;
}

QPixmap PinPopupDialog::fullImagePixmap() const {
    return full_pixmap_;
}

QPixmap PinPopupDialog::roiImagePixmap() const {
    return roi_pixmap_;
}

void PinPopupDialog::resizeEvent(QResizeEvent* event) {
    QDialog::resizeEvent(event);
    if (!has_target_) {
        return;
    }
    const int idx = observation_combo_->currentIndex();
    const SarDetectionRecord* det =
        (idx >= 0 && idx < detections_.size()) ? &detections_.at(idx) : nullptr;
    renderDetectionImages(det);
}

void PinPopupDialog::updateTargetSection() {
    target_title_label_->setText(
        QStringLiteral("#%1 (%2 gözlem)").arg(target_.target_id).arg(target_.observation_count));
    coords_label_->setText(QStringLiteral("%1, %2")
                               .arg(sanitizeFinite(target_.lat_deg, 0.0), 0, 'f', 6)
                               .arg(sanitizeFinite(target_.lon_deg, 0.0), 0, 'f', 6));
    updateOperatorBadge(target_.operator_status);
}

void PinPopupDialog::updateSelectedObservation() {
    const int idx = observation_combo_->currentIndex();
    const SarDetectionRecord* det =
        (idx >= 0 && idx < detections_.size()) ? &detections_.at(idx) : nullptr;

    renderDetectionImages(det);

    if (det == nullptr) {
        geo_source_label_->setText(QStringLiteral("-"));
        latency_label_->setText(QStringLiteral("-"));
        model_label_->setText(QStringLiteral("-"));
        vehicle_pose_label_->setText(QStringLiteral("-"));
        camera_mount_label_->setText(QStringLiteral("-"));
    } else {
        const QString geo_src = det->geo_source.trimmed().isEmpty()
                                    ? QStringLiteral("-")
                                    : det->geo_source.trimmed();
        geo_source_label_->setText(QStringLiteral("%1 | Track #%2").arg(geo_src).arg(det->track_id));
        latency_label_->setText(QStringLiteral("%1 ms").arg(det->latency_ms));
        model_label_->setText(
            det->model_name.trimmed().isEmpty() ? QStringLiteral("-") : det->model_name.trimmed());
        vehicle_pose_label_->setText(
            QStringLiteral("Alt %1 m | Y %2° R %3° P %4°")
                .arg(sanitizeFinite(det->rel_alt_m, 0.0), 0, 'f', 1)
                .arg(sanitizeFinite(det->yaw_deg, 0.0), 0, 'f', 1)
                .arg(sanitizeFinite(det->roll_deg, 0.0), 0, 'f', 1)
                .arg(sanitizeFinite(det->pitch_deg, 0.0), 0, 'f', 1));

        const std::string_view mount_frame_sv = sar::msg::mountFrameToString(det->camera_mount.frame);
        const QString mount_frame = QString::fromUtf8(mount_frame_sv.data(),
                                                      static_cast<int>(mount_frame_sv.size()));
        camera_mount_label_->setText(
            QStringLiteral("P %1° / R %2° / Y %3° | %4")
                .arg(sanitizeFinite(det->camera_mount.pitch_deg, 0.0), 0, 'f', 1)
                .arg(sanitizeFinite(det->camera_mount.roll_deg, 0.0), 0, 'f', 1)
                .arg(sanitizeFinite(det->camera_mount.yaw_deg, 0.0), 0, 'f', 1)
                .arg(mount_frame));
    }

    request_vlm_button_->setEnabled(!activeEventUuid().isEmpty());
}

void PinPopupDialog::renderDetectionImages(const SarDetectionRecord* det) {
    QImage src_img;
    if (det != nullptr && !det->image_path.isEmpty()) {
        src_img.load(det->image_path);
    }

    if (src_img.isNull() || src_img.width() <= 0 || src_img.height() <= 0) {
        full_pixmap_ = QPixmap();
        roi_pixmap_ = QPixmap();
        full_image_label_->setPixmap(QPixmap());
        roi_image_label_->setPixmap(QPixmap());
        if (det == nullptr || det->image_path.isEmpty()) {
            full_image_label_->setText(QStringLiteral("Görüntü yok"));
        } else {
            full_image_label_->setText(
                QStringLiteral("Görüntü yüklenemedi:\n%1").arg(det->image_path));
        }
        roi_image_label_->setText(QStringLiteral("ROI önizleme yok"));
        return;
    }

    const QSize full_target = full_image_label_->contentsRect().size().expandedTo(QSize(400, 240));
    const QSize roi_target = roi_image_label_->contentsRect().size().expandedTo(QSize(400, 180));

    const double bx = std::clamp(sanitizeFinite(det->bbox_norm.x, 0.0), 0.0, 1.0);
    const double by = std::clamp(sanitizeFinite(det->bbox_norm.y, 0.0), 0.0, 1.0);
    const double bw = std::clamp(sanitizeFinite(det->bbox_norm.w, 0.0), 0.0, 1.0 - bx);
    const double bh = std::clamp(sanitizeFinite(det->bbox_norm.h, 0.0), 0.0, 1.0 - by);
    const int conf_pct = std::clamp(
        static_cast<int>(std::llround(sanitizeFinite(det->confidence, 0.0) * 100.0)),
        0,
        100);
    const QString conf_caption = QStringLiteral("%%1").arg(conf_pct);

    // 1. Full frame with bbox_norm + confidence caption
    QImage scaled_full =
        ensureDrawableFormat(src_img.scaled(full_target, Qt::KeepAspectRatio, Qt::SmoothTransformation));
    if (bw > 1e-6 && bh > 1e-6) {
        const QRectF full_box(bx * static_cast<double>(scaled_full.width()),
                              by * static_cast<double>(scaled_full.height()),
                              bw * static_cast<double>(scaled_full.width()),
                              bh * static_cast<double>(scaled_full.height()));
        drawBboxOverlay(scaled_full, full_box, conf_caption);
    }
    full_pixmap_ = QPixmap::fromImage(scaled_full);
    full_image_label_->setText(QString());
    full_image_label_->setPixmap(full_pixmap_);

    // 2. GCS-cropped ROI zoom around bbox_norm with 35% context padding on each side
    if (bw > 1e-6 && bh > 1e-6) {
        const int img_w = src_img.width();
        const int img_h = src_img.height();
        const double src_x = bx * static_cast<double>(img_w);
        const double src_y = by * static_cast<double>(img_h);
        const double src_w = bw * static_cast<double>(img_w);
        const double src_h = bh * static_cast<double>(img_h);
        const double pad_x = src_w * kRoiContextPaddingRatio;
        const double pad_y = src_h * kRoiContextPaddingRatio;

        const double crop_left = std::max(0.0, src_x - pad_x);
        const double crop_top = std::max(0.0, src_y - pad_y);
        const double crop_right = std::min(static_cast<double>(img_w), src_x + src_w + pad_x);
        const double crop_bottom = std::min(static_cast<double>(img_h), src_y + src_h + pad_y);

        const int x0 = std::clamp(static_cast<int>(std::floor(crop_left)), 0, img_w - 1);
        const int y0 = std::clamp(static_cast<int>(std::floor(crop_top)), 0, img_h - 1);
        const int x1 = std::clamp(static_cast<int>(std::ceil(crop_right)), x0 + 1, img_w);
        const int y1 = std::clamp(static_cast<int>(std::ceil(crop_bottom)), y0 + 1, img_h);
        const QRect crop_rect(x0, y0, x1 - x0, y1 - y0);

        const QImage cropped = src_img.copy(crop_rect);
        QImage scaled_roi = ensureDrawableFormat(
            cropped.scaled(roi_target, Qt::KeepAspectRatio, Qt::SmoothTransformation));

        const double sx = static_cast<double>(scaled_roi.width()) / static_cast<double>(crop_rect.width());
        const double sy = static_cast<double>(scaled_roi.height()) / static_cast<double>(crop_rect.height());
        const QRectF roi_box((src_x - static_cast<double>(crop_rect.x())) * sx,
                             (src_y - static_cast<double>(crop_rect.y())) * sy,
                             src_w * sx,
                             src_h * sy);
        drawBboxOverlay(scaled_roi, roi_box, conf_caption);
        roi_pixmap_ = QPixmap::fromImage(scaled_roi);
    } else {
        const QImage scaled_roi =
            ensureDrawableFormat(src_img.scaled(roi_target, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        roi_pixmap_ = QPixmap::fromImage(scaled_roi);
    }

    roi_image_label_->setText(QString());
    roi_image_label_->setPixmap(roi_pixmap_);
}

void PinPopupDialog::updateOperatorBadge(OperatorStatus status) {
    switch (status) {
        case OperatorStatus::Pending:
            setBadgeVisual(operator_status_badge_, QStringLiteral("BEKLEMEDE"), "danger");
            break;
        case OperatorStatus::Confirmed:
            setBadgeVisual(operator_status_badge_, QStringLiteral("ONAYLI"), "success");
            break;
        case OperatorStatus::FalsePositive:
            setBadgeVisual(operator_status_badge_, QStringLiteral("YANLIŞ ALARM"), "muted");
            break;
    }
}

void PinPopupDialog::updateVlmSection() {
    setBadgeVisual(vlm_status_badge_,
                   labelForVlmStatus(target_.vlm_status),
                   badgeRoleForVlmStatus(target_.vlm_status));
    vlm_status_badge_->setProperty("vlmStatus", vlmStatusToString(target_.vlm_status));

    auto applyTriageBadgeStyle = [this](const std::string& triyaj) {
        if (triyaj == "kirmizi") {
            vlm_triage_badge_->setText(QStringLiteral("KIRMIZI — ACİL"));
            vlm_triage_badge_->setStyleSheet(QStringLiteral(
                "background-color: #C83232; color: #FFFFFF; border: 1px solid #FF8A8A; padding: 2px 8px; font-weight: bold;"));
        } else if (triyaj == "sari") {
            vlm_triage_badge_->setText(QStringLiteral("SARI — GECİKTİRİLEBİLİR"));
            vlm_triage_badge_->setStyleSheet(QStringLiteral(
                "background-color: #D49B1A; color: #141414; border: 1px solid #FFE082; padding: 2px 8px; font-weight: bold;"));
        } else if (triyaj == "yesil") {
            vlm_triage_badge_->setText(QStringLiteral("YEŞİL — BEKLEYEBİLİR"));
            vlm_triage_badge_->setStyleSheet(QStringLiteral(
                "background-color: #2E8B57; color: #FFFFFF; border: 1px solid #8CE0B0; padding: 2px 8px; font-weight: bold;"));
        } else {
            vlm_triage_badge_->setText(QStringLiteral("BELİRSİZ"));
            vlm_triage_badge_->setStyleSheet(QStringLiteral(
                "background-color: #2C3036; color: #CBD2DB; border: 1px solid #4A505A; padding: 2px 8px; font-weight: bold;"));
        }
    };

    if (!target_.has_vlm_assessment) {
        applyTriageBadgeStyle("belirsiz");
        vlm_risk_value_->setText(QStringLiteral("-"));
        vlm_position_value_->setText(QStringLiteral("-"));
        vlm_movement_value_->setText(QStringLiteral("-"));
        vlm_injury_value_->setText(QStringLiteral("-"));
        vlm_environment_value_->setText(QStringLiteral("-"));
        vlm_summary_value_->setText(QStringLiteral("Veri bekleniyor"));
        return;
    }

    applyTriageBadgeStyle(target_.vlm_assessment.triyaj);
    const int triage_idx = triage_override_combo_->findData(
        QString::fromStdString(target_.vlm_assessment.triyaj));
    if (triage_idx >= 0) {
        triage_override_combo_->setCurrentIndex(triage_idx);
    }
    vlm_risk_value_->setText(valueOrDash(target_.vlm_assessment.risk_analizi));
    vlm_position_value_->setText(valueOrDash(target_.vlm_assessment.pozisyon));
    vlm_movement_value_->setText(valueOrDash(target_.vlm_assessment.hareket_ipucu));

    const QString injury = valueOrDash(target_.vlm_assessment.gorunur_yaralanma);
    const QString injury_note = QString::fromStdString(target_.vlm_assessment.yaralanma_notu).trimmed();
    vlm_injury_value_->setText(injury_note.isEmpty()
                                   ? injury
                                   : QStringLiteral("%1 (%2)").arg(injury, injury_note));

    vlm_environment_value_->setText(valueOrDash(target_.vlm_assessment.cevre_enkaz));

    const QString summary = QString::fromStdString(target_.vlm_assessment.ozet).trimmed();
    vlm_summary_value_->setText(summary.isEmpty() ? QStringLiteral("Veri bekleniyor") : summary);
}

void PinPopupDialog::submitOperatorStatus(OperatorStatus status) {
    if (!has_target_) {
        return;
    }
    const QString note = note_edit_->text();
    target_.operator_status = status;
    target_.operator_note = note;
    updateOperatorBadge(status);
    emit operatorStatusSubmitted(target_.target_id, status, note);
}

} // namespace sar::gcs
