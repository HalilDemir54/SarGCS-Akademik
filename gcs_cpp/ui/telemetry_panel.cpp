#include "ui/telemetry_panel.hpp"

#include <cmath>
#include <utility>

#include <QComboBox>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QStyle>
#include <QVBoxLayout>

#include "ui/telemetry_plot_widget.hpp"

namespace sar::gcs {

namespace {

void setBadgeStyle(QLabel* label, const QString& text, const char* badge_role) {
    if (label == nullptr) {
        return;
    }
    if (label->text() == text && label->property("badge").toString() == QLatin1String(badge_role)) {
        return;
    }
    label->setText(text);
    label->setProperty("badge", QString::fromLatin1(badge_role));
    if (label->style() != nullptr) {
        label->style()->unpolish(label);
        label->style()->polish(label);
    }
}

QFrame* createMetricCard(const QString& title, QLabel*& out_value, QWidget* parent) {
    auto* card = new QFrame(parent);
    card->setProperty("card", true);
    card->setFrameShape(QFrame::StyledPanel);

    auto* layout = new QVBoxLayout(card);
    layout->setContentsMargins(6, 4, 6, 4);
    layout->setSpacing(2);

    auto* title_label = new QLabel(title, card);
    title_label->setProperty("muted", true);

    out_value = new QLabel(QStringLiteral("--"), card);
    out_value->setProperty("tabular", true);
    out_value->setWordWrap(true);

    layout->addWidget(title_label);
    layout->addWidget(out_value);
    return card;
}

QFrame* createSectionDivider(QWidget* parent) {
    auto* line = new QFrame(parent);
    line->setFrameShape(QFrame::HLine);
    line->setFixedHeight(1);
    line->setStyleSheet(QStringLiteral("background-color: #2A2A2A; border: none;"));
    return line;
}

QString formatNum(double value, int decimals, const QString& suffix = QString()) {
    if (!std::isfinite(value)) {
        return QStringLiteral("--");
    }
    return QString::number(value, 'f', decimals) + suffix;
}

QString resolveModeText(const VehicleState& state) {
    if (modeFromCustomMode(state.custom_mode) != ArduCopterMode::Unknown) {
        return modeToString(state.custom_mode);
    }
    if (state.flight_mode != ArduCopterMode::Unknown) {
        return modeToString(static_cast<std::uint32_t>(state.flight_mode));
    }
    return modeToString(state.custom_mode);
}

const char* linkBadgeRole(LinkState state) noexcept {
    switch (state) {
        case LinkState::Disconnected:
            return "muted";
        case LinkState::Connecting:
            return "warning";
        case LinkState::Connected:
            return "success";
        case LinkState::LinkLost:
            return "danger";
    }
    return "muted";
}

const char* gpsBadgeRole(GpsFixType fix) noexcept {
    switch (fix) {
        case GpsFixType::Fix3D:
        case GpsFixType::Dgps:
        case GpsFixType::RtkFloat:
        case GpsFixType::RtkFixed:
            return "success";
        case GpsFixType::Fix2D:
            return "warning";
        case GpsFixType::NoGps:
        case GpsFixType::NoFix:
            return "danger";
    }
    return "muted";
}

} // namespace

TelemetryPanel::TelemetryPanel(QWidget* parent)
    : QWidget(parent)
    , confirm_callback_(makeDefaultConfirmCallback()) {
    qRegisterMetaType<ArduCopterMode>("ArduCopterMode");

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(4, 4, 4, 4);
    root->setSpacing(5);

    // Status header badges (explicit text + color)
    auto* badges_layout = new QGridLayout();
    badges_layout->setSpacing(4);

    link_badge_ = new QLabel(this);
    link_badge_->setAlignment(Qt::AlignCenter);
    armed_badge_ = new QLabel(this);
    armed_badge_->setAlignment(Qt::AlignCenter);
    mode_badge_ = new QLabel(this);
    mode_badge_->setAlignment(Qt::AlignCenter);
    gps_badge_ = new QLabel(this);
    gps_badge_->setAlignment(Qt::AlignCenter);

    badges_layout->addWidget(link_badge_, 0, 0);
    badges_layout->addWidget(armed_badge_, 0, 1);
    badges_layout->addWidget(mode_badge_, 1, 0);
    badges_layout->addWidget(gps_badge_, 1, 1);
    root->addLayout(badges_layout);

    root->addWidget(createSectionDivider(this));

    // Metric cards grid
    auto* cards_grid = new QGridLayout();
    cards_grid->setSpacing(4);
    cards_grid->addWidget(createMetricCard(QStringLiteral("İrtifa (AGL / AMSL)"), altitude_value_, this), 0, 0);
    cards_grid->addWidget(createMetricCard(QStringLiteral("Hız (Yer / Hava / Tırmanış)"), speed_value_, this), 0, 1);
    cards_grid->addWidget(createMetricCard(QStringLiteral("Batarya (V / A / %)"), battery_value_, this), 1, 0);
    cards_grid->addWidget(createMetricCard(QStringLiteral("GPS (Fix / HDOP / Uydu)"), gps_detail_value_, this), 1, 1);

    auto* loss_card = createMetricCard(QStringLiteral("Paket Kaybı"), packet_loss_value_, this);
    cards_grid->addWidget(loss_card, 2, 0, 1, 2);
    root->addLayout(cards_grid);

    root->addWidget(createSectionDivider(this));

    // Mode selection & Home controls
    auto* mode_row = new QHBoxLayout();
    mode_row->setSpacing(6);

    mode_combo_ = new QComboBox(this);
    mode_combo_->setObjectName(QStringLiteral("modeCombo"));
    const std::pair<const char*, ArduCopterMode> kModes[] = {
        {"STABILIZE", ArduCopterMode::Stabilize},
        {"ALT_HOLD", ArduCopterMode::AltHold},
        {"LOITER", ArduCopterMode::Loiter},
        {"GUIDED", ArduCopterMode::Guided},
        {"AUTO", ArduCopterMode::Auto},
        {"RTL", ArduCopterMode::Rtl},
        {"LAND", ArduCopterMode::Land},
        {"POSHOLD", ArduCopterMode::PosHold},
    };
    for (const auto& [label, mode] : kModes) {
        mode_combo_->addItem(QString::fromLatin1(label), QVariant::fromValue(mode));
    }

    apply_mode_button_ = new QPushButton(QStringLiteral("Mod Uygula"), this);
    apply_mode_button_->setObjectName(QStringLiteral("applyModeButton"));
    apply_mode_button_->setProperty("role", QStringLiteral("primary"));

    set_home_button_ = new QPushButton(QStringLiteral("Home Ata"), this);
    set_home_button_->setObjectName(QStringLiteral("setHomeButton"));

    mode_row->addWidget(mode_combo_, 1);
    mode_row->addWidget(apply_mode_button_);
    mode_row->addWidget(set_home_button_);
    root->addLayout(mode_row);

    // Confirmation-guarded critical flight commands
    auto* cmd_grid = new QGridLayout();
    cmd_grid->setSpacing(6);

    arm_button_ = new QPushButton(QStringLiteral("ARM"), this);
    arm_button_->setObjectName(QStringLiteral("armButton"));
    arm_button_->setProperty("role", QStringLiteral("warning"));

    disarm_button_ = new QPushButton(QStringLiteral("DISARM"), this);
    disarm_button_->setObjectName(QStringLiteral("disarmButton"));

    force_arm_button_ = new QPushButton(QStringLiteral("Force ARM"), this);
    force_arm_button_->setObjectName(QStringLiteral("forceArmButton"));
    force_arm_button_->setProperty("role", QStringLiteral("danger"));

    rtl_button_ = new QPushButton(QStringLiteral("RTL"), this);
    rtl_button_->setObjectName(QStringLiteral("rtlButton"));
    rtl_button_->setProperty("role", QStringLiteral("warning"));

    land_button_ = new QPushButton(QStringLiteral("LAND"), this);
    land_button_->setObjectName(QStringLiteral("landButton"));
    land_button_->setProperty("role", QStringLiteral("danger"));

    cmd_grid->addWidget(arm_button_, 0, 0);
    cmd_grid->addWidget(disarm_button_, 0, 1);
    cmd_grid->addWidget(force_arm_button_, 0, 2);
    cmd_grid->addWidget(rtl_button_, 1, 0);
    cmd_grid->addWidget(land_button_, 1, 1, 1, 2);
    root->addLayout(cmd_grid);

    root->addWidget(createSectionDivider(this));
    plot_widget_ = new TelemetryPlotWidget(this);
    root->addWidget(plot_widget_);

    root->addStretch(1);

    connect(apply_mode_button_, &QPushButton::clicked, this, [this]() {
        const auto mode = mode_combo_->currentData().value<ArduCopterMode>();
        if (mode == ArduCopterMode::Rtl &&
            !confirmCriticalAction(
                QStringLiteral("Mod Değişikliği Onayı (RTL)"),
                QStringLiteral("İHA kalkış noktasına dönüş (RTL) moduna alınacak. "
                               "Dönüş yüksekliği ve hava sahası güvenli mi?"))) {
            return;
        }
        if (mode == ArduCopterMode::Land &&
            !confirmCriticalAction(
                QStringLiteral("Mod Değişikliği Onayı (LAND)"),
                QStringLiteral("İHA bulunduğu konuma iniş (LAND) moduna geçirilecek. "
                               "İniş alanı engellerden arındırılmış mı?"))) {
            return;
        }
        emit flightModeRequested(mode);
    });
    connect(set_home_button_, &QPushButton::clicked, this, &TelemetryPanel::setHomeRequested);

    connect(arm_button_, &QPushButton::clicked, this, [this]() {
        if (confirmCriticalAction(
                QStringLiteral("ARM Onayı"),
                QStringLiteral("Araç motorları çalıştırılacak (ARM). Pervanelerin çevresinin güvenli "
                               "olduğundan emin misiniz?"))) {
            emit armDisarmRequested(true, false);
        }
    });
    connect(disarm_button_, &QPushButton::clicked, this, [this]() {
        if (confirmCriticalAction(
                QStringLiteral("DISARM Onayı"),
                QStringLiteral("Motorlar durdurulacak (DISARM). Araç havadaysa düşecektir. "
                               "Devam etmek istiyor musunuz?"))) {
            emit armDisarmRequested(false, false);
        }
    });
    connect(force_arm_button_, &QPushButton::clicked, this, [this]() {
        if (confirmCriticalAction(
                QStringLiteral("Force ARM (Zorunlu ARM) Onayı"),
                QStringLiteral("DİKKAT: Force ARM tüm uçuş öncesi güvenlik kontrollerini devre dışı "
                               "bırakır ve motorları zorla başlatır! Devam edilsin mi?"))) {
            emit armDisarmRequested(true, true);
        }
    });
    connect(rtl_button_, &QPushButton::clicked, this, [this]() {
        if (confirmCriticalAction(
                QStringLiteral("RTL (Kalkışa Dön) Onayı"),
                QStringLiteral("İHA kalkış noktasına dönüş (RTL) moduna alınacak. "
                               "Dönüş yüksekliği ve hava sahası güvenli mi?"))) {
            emit rtlRequested();
        }
    });
    connect(land_button_, &QPushButton::clicked, this, [this]() {
        if (confirmCriticalAction(
                QStringLiteral("LAND (İniş) Onayı"),
                QStringLiteral("İHA bulunduğu konuma iniş (LAND) moduna geçirilecek. "
                               "İniş alanı engellerden arındırılmış mı?"))) {
            emit landRequested();
        }
    });

    updateState(VehicleState{}, LinkState::Disconnected);
}

void TelemetryPanel::updateState(const VehicleState& state, LinkState link_state) {
    const QString link_text = (link_state == LinkState::Disconnected)
                                  ? QStringLiteral("BEKLENİYOR / BAĞLI DEĞİL")
                                  : linkStateToString(link_state);
    setBadgeStyle(link_badge_, link_text, linkBadgeRole(link_state));

    setBadgeStyle(armed_badge_,
                  state.armed ? QStringLiteral("ARMED") : QStringLiteral("DISARMED"),
                  state.armed ? "danger" : (link_state == LinkState::Connected ? "success" : "muted"));

    const QString mode_text = (link_state == LinkState::Disconnected)
                                  ? QStringLiteral("MOD: --")
                                  : resolveModeText(state);
    const char* mode_role = (link_state == LinkState::Disconnected)
                                ? "muted"
                                : ((state.flight_mode == ArduCopterMode::Rtl || state.flight_mode == ArduCopterMode::Land)
                                       ? "warning"
                                       : "info");
    setBadgeStyle(mode_badge_, mode_text, mode_role);

    setBadgeStyle(gps_badge_,
                  gpsFixToString(state.gps_fix, state.satellites_visible),
                  link_state == LinkState::Disconnected ? "muted" : gpsBadgeRole(state.gps_fix));

    if (link_state == LinkState::Disconnected) {
        altitude_value_->setText(QStringLiteral("-- m / -- m"));
        speed_value_->setText(QStringLiteral("-- / -- / -- m/s"));
        battery_value_->setText(QStringLiteral("-- V | -- A | --%"));
        gps_detail_value_->setText(QStringLiteral("NO GPS | HDOP --"));
        packet_loss_value_->setText(QStringLiteral("--%"));
        return;
    }

    altitude_value_->setText(QStringLiteral("%1 m AGL / %2 m AMSL")
                                 .arg(formatNum(state.rel_alt_m, 1))
                                 .arg(formatNum(state.amsl_alt_m, 1)));

    const QString climb_prefix = (std::isfinite(state.climbrate_mps) && state.climbrate_mps >= 0.0)
                                     ? QStringLiteral("+")
                                     : QString();
    speed_value_->setText(QStringLiteral("%1 / %2 / %3%4 m/s")
                              .arg(formatNum(state.groundspeed_mps, 1))
                              .arg(formatNum(state.airspeed_mps, 1))
                              .arg(climb_prefix)
                              .arg(formatNum(state.climbrate_mps, 1)));

    const QString pct_text = (state.battery_pct >= 0)
                                 ? QStringLiteral("%1%").arg(state.battery_pct)
                                 : QStringLiteral("--%");
    battery_value_->setText(QStringLiteral("%1 V | %2 A | %3")
                                .arg(formatNum(state.battery_v, 2))
                                .arg(formatNum(state.battery_a, 1))
                                .arg(pct_text));

    gps_detail_value_->setText(QStringLiteral("%1 | HDOP %2")
                                   .arg(gpsFixToString(state.gps_fix, state.satellites_visible))
                                   .arg(formatNum(state.gps_hdop, 2)));

    packet_loss_value_->setText(QStringLiteral("%1%").arg(formatNum(state.packet_loss_pct, 1)));
    if (plot_widget_ != nullptr) {
        plot_widget_->addSample(state);
    }
}

void TelemetryPanel::setConfirmCallback(ConfirmCallback callback) {
    if (callback) {
        confirm_callback_ = std::move(callback);
    } else {
        confirm_callback_ = makeDefaultConfirmCallback();
    }
}

TelemetryPanel::ConfirmCallback TelemetryPanel::makeDefaultConfirmCallback() {
    return [this](const QString& title, const QString& body) {
        return QMessageBox::question(
                   this,
                   title,
                   body,
                   QMessageBox::Yes | QMessageBox::No,
                   QMessageBox::No) == QMessageBox::Yes;
    };
}

bool TelemetryPanel::confirmCriticalAction(const QString& title, const QString& body) {
    if (!confirm_callback_) {
        confirm_callback_ = makeDefaultConfirmCallback();
    }
    return confirm_callback_(title, body);
}

} // namespace sar::gcs
