#include "ui/telemetry_plot_widget.hpp"

#include <algorithm>
#include <cmath>

#include <QHBoxLayout>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QVBoxLayout>

namespace sar::gcs {

TelemetryPlotWidget::TelemetryPlotWidget(QWidget* parent)
    : QWidget(parent) {
    setObjectName(QStringLiteral("telemetryPlotWidget"));
    setMinimumHeight(130);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 2, 0, 0);
    root->setSpacing(4);

    auto* header = new QHBoxLayout();
    header->setSpacing(6);

    metric_combo_ = new QComboBox(this);
    metric_combo_->setObjectName(QStringLiteral("telemetryPlotMetricCombo"));
    metric_combo_->addItem(QStringLiteral("İrtifa (m)"), static_cast<int>(Metric::AltitudeM));
    metric_combo_->addItem(QStringLiteral("Yer Hızı (m/s)"), static_cast<int>(Metric::GroundSpeedMps));
    metric_combo_->addItem(QStringLiteral("Batarya (V)"), static_cast<int>(Metric::BatteryV));
    metric_combo_->addItem(QStringLiteral("Paket Kaybı (%)"), static_cast<int>(Metric::PacketLossPct));
    header->addWidget(metric_combo_);

    stats_label_ = new QLabel(QStringLiteral("-- | min -- | maks --"), this);
    stats_label_->setObjectName(QStringLiteral("telemetryPlotStatsLabel"));
    stats_label_->setProperty("tabular", true);
    stats_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    header->addWidget(stats_label_, 1);

    root->addLayout(header);
    root->addStretch(1);

    connect(metric_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
        metric_ = static_cast<Metric>(metric_combo_->currentData().toInt());
        updateStatsLabel();
        update();
    });
}

void TelemetryPlotWidget::addSample(const VehicleState& state) {
    Sample s;
    s.alt_m = std::isfinite(state.rel_alt_m) ? state.rel_alt_m : 0.0;
    s.speed_mps = std::isfinite(state.groundspeed_mps) ? state.groundspeed_mps : 0.0;
    s.batt_v = std::isfinite(state.battery_v) ? state.battery_v : 0.0;
    s.loss_pct = std::isfinite(state.packet_loss_pct) ? state.packet_loss_pct : 0.0;

    if (samples_.size() >= kMaxSamples) {
        samples_.removeFirst();
    }
    samples_.append(s);
    updateStatsLabel();
    update();
}

void TelemetryPlotWidget::setMetric(Metric metric) {
    metric_ = metric;
    if (metric_combo_ != nullptr) {
        const int idx = metric_combo_->findData(static_cast<int>(metric));
        if (idx >= 0) {
            metric_combo_->setCurrentIndex(idx);
        }
    }
    updateStatsLabel();
    update();
}

void TelemetryPlotWidget::clear() {
    samples_.clear();
    updateStatsLabel();
    update();
}

int TelemetryPlotWidget::sampleCount() const noexcept {
    return samples_.size();
}

TelemetryPlotWidget::Metric TelemetryPlotWidget::currentMetric() const noexcept {
    return metric_;
}

double TelemetryPlotWidget::valueFor(const Sample& s) const noexcept {
    switch (metric_) {
        case Metric::AltitudeM: return s.alt_m;
        case Metric::GroundSpeedMps: return s.speed_mps;
        case Metric::BatteryV: return s.batt_v;
        case Metric::PacketLossPct: return s.loss_pct;
    }
    return s.alt_m;
}

void TelemetryPlotWidget::updateStatsLabel() {
    if (stats_label_ == nullptr) {
        return;
    }
    if (samples_.isEmpty()) {
        stats_label_->setText(QStringLiteral("-- | min -- | maks --"));
        return;
    }
    double min_v = valueFor(samples_.first());
    double max_v = min_v;
    for (const Sample& s : samples_) {
        const double v = valueFor(s);
        min_v = std::min(min_v, v);
        max_v = std::max(max_v, v);
    }
    const double cur_v = valueFor(samples_.last());
    stats_label_->setText(QStringLiteral("%1 | %2..%3")
                              .arg(cur_v, 0, 'f', 1)
                              .arg(min_v, 0, 'f', 1)
                              .arg(max_v, 0, 'f', 1));
}

void TelemetryPlotWidget::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const int top_offset = metric_combo_ ? (metric_combo_->height() + 8) : 28;
    const QRectF plot_rect(2.0, static_cast<double>(top_offset),
                           std::max(10.0, static_cast<double>(width() - 4)),
                           std::max(24.0, static_cast<double>(height() - top_offset - 2)));

    p.fillRect(plot_rect, QColor(QStringLiteral("#121417")));
    p.setPen(QPen(QColor(QStringLiteral("#2C3036")), 1.0));
    p.drawRect(plot_rect);

    // Subtle horizontal grid lines
    for (int g = 1; g < 4; ++g) {
        const double y = plot_rect.top() + (plot_rect.height() * static_cast<double>(g)) / 4.0;
        p.drawLine(QPointF(plot_rect.left(), y), QPointF(plot_rect.right(), y));
    }

    if (samples_.size() < 2) {
        p.setPen(QColor(QStringLiteral("#7C8591")));
        p.drawText(plot_rect, Qt::AlignCenter, QStringLiteral("Telemetri bekleniyor"));
        return;
    }

    double min_v = valueFor(samples_.first());
    double max_v = min_v;
    for (const Sample& s : samples_) {
        const double v = valueFor(s);
        min_v = std::min(min_v, v);
        max_v = std::max(max_v, v);
    }
    const double span = std::max(1.0, max_v - min_v);
    const double pad = span * 0.12;
    const double lo = min_v - pad;
    const double hi = max_v + pad;
    const double range = std::max(1e-3, hi - lo);

    QPainterPath path;
    const int n = samples_.size();
    for (int i = 0; i < n; ++i) {
        const double x = plot_rect.left() +
                         (plot_rect.width() * static_cast<double>(i)) / static_cast<double>(std::max(1, n - 1));
        const double norm = (valueFor(samples_.at(i)) - lo) / range;
        const double y = plot_rect.bottom() - norm * plot_rect.height();
        if (i == 0) {
            path.moveTo(x, y);
        } else {
            path.lineTo(x, y);
        }
    }

    QColor stroke(QStringLiteral("#5CA8E6"));
    if (metric_ == Metric::BatteryV) {
        stroke = QColor(QStringLiteral("#E5B33A"));
    } else if (metric_ == Metric::PacketLossPct) {
        stroke = QColor(QStringLiteral("#E05252"));
    } else if (metric_ == Metric::GroundSpeedMps) {
        stroke = QColor(QStringLiteral("#4EBA78"));
    }

    p.setPen(QPen(stroke, 1.8));
    p.drawPath(path);
}

} // namespace sar::gcs
