#include "ui/failsafe_banner_widget.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStyle>

namespace sar::gcs {

FailsafeBannerWidget::FailsafeBannerWidget(QWidget* parent) : QWidget(parent) {
    setObjectName(QStringLiteral("failsafeBanner"));
    setFixedHeight(28);

    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(8, 2, 8, 2);
    layout->setSpacing(10);

    severity_label_ = new QLabel(QStringLiteral("BAĞLI DEĞİL"), this);
    severity_label_->setObjectName(QStringLiteral("failsafeSeverityBadge"));
    severity_label_->setProperty("badge", QStringLiteral("muted"));
    layout->addWidget(severity_label_);

    summary_label_ = new QLabel(QStringLiteral("Telemetri bağlantısı kapalı"), this);
    summary_label_->setObjectName(QStringLiteral("failsafeSummaryLabel"));
    summary_label_->setProperty("tabular", true);
    summary_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    summary_label_->setMinimumWidth(0);
    layout->addWidget(summary_label_, 1);

    detail_label_ = new QLabel(QString(), this);
    detail_label_->setObjectName(QStringLiteral("failsafeDetailLabel"));
    detail_label_->setProperty("muted", true);
    detail_label_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    detail_label_->setMinimumWidth(0);
    layout->addWidget(detail_label_, 2);

    clear_button_ = new QPushButton(QStringLiteral("Uyarıları Temizle"), this);
    clear_button_->setObjectName(QStringLiteral("clearFailsafeButton"));
    clear_button_->setFixedHeight(22);
    clear_button_->setVisible(false);
    layout->addWidget(clear_button_);

    connect(clear_button_, &QPushButton::clicked, this, &FailsafeBannerWidget::clearRequested);
}

void FailsafeBannerWidget::setAlerts(const QList<FailsafeAlert>& alerts,
                                     FailsafeSeverity highest,
                                     LinkState link_state) {
    auto applyBadge = [](QLabel* lbl, const QString& text, const char* kind) {
        lbl->setText(text);
        lbl->setProperty("badge", QString::fromLatin1(kind));
        lbl->style()->unpolish(lbl);
        lbl->style()->polish(lbl);
    };

    if (link_state == LinkState::Disconnected) {
        applyBadge(severity_label_, QStringLiteral("BAĞLI DEĞİL"), "muted");
        summary_label_->setText(QStringLiteral("Telemetri bağlantısı kapalı"));
        detail_label_->setText(QStringLiteral("UDP (Pi 5 / Wi-Fi) veya Micro-USB COM portundan bağlanın."));
        clear_button_->setVisible(false);
        return;
    }

    if (alerts.isEmpty()) {
        applyBadge(severity_label_, QStringLiteral("PRE-ARM OK"), "success");
        summary_label_->setText(QStringLiteral("Tüm uçuş sistemleri normal"));
        detail_label_->setText(QStringLiteral("Failsafe uyarısı yok."));
        clear_button_->setVisible(false);
        return;
    }

    const FailsafeAlert& top = alerts.first();
    const QString count_suffix =
        alerts.size() > 1 ? QStringLiteral("  [+%1 uyarı]").arg(alerts.size() - 1) : QString();

    if (highest == FailsafeSeverity::Critical) {
        applyBadge(severity_label_, QStringLiteral("FAILSAFE / KRİTİK"), "danger");
    } else {
        applyBadge(severity_label_, QStringLiteral("UYARI"), "warning");
    }
    summary_label_->setText(top.title + count_suffix);
    detail_label_->setText(top.detail);
    clear_button_->setVisible(true);
}

} // namespace sar::gcs
