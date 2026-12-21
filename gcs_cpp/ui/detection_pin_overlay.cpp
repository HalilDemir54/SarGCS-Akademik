#include "ui/detection_pin_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QList>
#include <QPainter>
#include <QPen>
#include <QRectF>
#include <QStringList>

#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "sar_protocol/geo.hpp"
#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

[[nodiscard]] bool isFiniteCoordinate(double lat_deg, double lon_deg) noexcept {
    return std::isfinite(lat_deg) && std::isfinite(lon_deg) &&
           lat_deg >= -90.0 && lat_deg <= 90.0 &&
           lon_deg >= -180.0 && lon_deg <= 180.0;
}

[[nodiscard]] QFont makeMonoFont(int pixel_size, bool bold) {
    QFont font(QStringLiteral("Cascadia Mono"));
    font.setStyleHint(QFont::Monospace);
    font.setFamilies({QStringLiteral("Cascadia Mono"),
                      QStringLiteral("Consolas"),
                      QStringLiteral("monospace")});
    font.setPixelSize(pixel_size);
    font.setBold(bold);
    return font;
}

} // namespace

DetectionPinOverlay::DetectionPinOverlay(SarDetectionStore* store,
                                         OfflineMapWidget* map_widget,
                                         QObject* parent)
    : QObject(parent)
    , store_(store)
    , map_widget_(map_widget) {
    if (!store_.isNull()) {
        connect(store_, &SarDetectionStore::targetAdded, this, [this](const SarTarget&) {
            triggerRefresh();
        });
        connect(store_, &SarDetectionStore::targetUpdated, this, [this](const SarTarget&) {
            triggerRefresh();
        });
        connect(store_, &SarDetectionStore::groundTruthChanged, this, [this]() {
            triggerRefresh();
        });
    }
}

void DetectionPinOverlay::setMapWidget(OfflineMapWidget* map_widget) noexcept {
    map_widget_ = map_widget;
    if (!map_widget_.isNull()) {
        map_widget_->update();
    }
}

void DetectionPinOverlay::setSelectedTargetId(std::optional<std::uint32_t> target_id) {
    if (selected_target_id_ == target_id) {
        return;
    }
    selected_target_id_ = target_id;
    triggerRefresh();
}

std::optional<std::uint32_t> DetectionPinOverlay::selectedTargetId() const noexcept {
    return selected_target_id_;
}

void DetectionPinOverlay::setHideFalsePositives(bool hide) {
    if (hide_false_positives_ == hide) {
        return;
    }
    hide_false_positives_ = hide;
    triggerRefresh();
}

bool DetectionPinOverlay::hideFalsePositives() const noexcept {
    return hide_false_positives_;
}

void DetectionPinOverlay::setShowGroundTruthErrors(bool show) {
    if (show_gt_errors_ == show) {
        return;
    }
    show_gt_errors_ = show;
    triggerRefresh();
}

bool DetectionPinOverlay::showGroundTruthErrors() const noexcept {
    return show_gt_errors_;
}

void DetectionPinOverlay::setGtPickMode(bool enabled) {
    if (gt_pick_mode_ == enabled) {
        return;
    }
    gt_pick_mode_ = enabled;
    updateMapCursor();
    emit gtPickModeChanged(gt_pick_mode_);
    triggerRefresh();
}

bool DetectionPinOverlay::isGtPickMode() const noexcept {
    return gt_pick_mode_;
}

void DetectionPinOverlay::paint(QPainter& painter, const MapProjection& proj) {
    last_proj_ = proj;
    if (!proj.geoToScreen || store_.isNull()) {
        return;
    }

    const QList<SarTarget> targets = store_->targets();
    const QList<GroundTruthPoint> gt_points = store_->groundTruthPoints();

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    const QFont pin_font = makeMonoFont(11, true);
    const QFont label_font = makeMonoFont(10, true);
    const QFontMetricsF pin_fm(pin_font);
    const QFontMetricsF label_fm(label_font);

    // 1. Optional Ground-Truth error lines and crisp white crosshairs
    if (show_gt_errors_ && !gt_points.isEmpty()) {
        const QColor line_color(QStringLiteral("#B0B0B0"));
        const QColor pill_bg(14, 14, 14, 232);
        const QColor pill_border(QString::fromLatin1(kBorder));
        const QColor pill_text(QString::fromLatin1(kTextPrimary));

        for (const SarTarget& target : targets) {
            if (target.operator_status == OperatorStatus::FalsePositive) {
                continue;
            }
            if (!isFiniteCoordinate(target.lat_deg, target.lon_deg)) {
                continue;
            }

            const sar::geo::GeoPoint t_geo{target.lat_deg, target.lon_deg};
            double best_dist_m = std::numeric_limits<double>::infinity();
            const GroundTruthPoint* best_gt = nullptr;

            for (const GroundTruthPoint& gt : gt_points) {
                if (!isFiniteCoordinate(gt.lat_deg, gt.lon_deg)) {
                    continue;
                }
                const auto dist_res =
                    sar::geo::haversineDistanceMeters(t_geo, sar::geo::GeoPoint{gt.lat_deg, gt.lon_deg});
                if (dist_res.ok() && std::isfinite(*dist_res.value) && *dist_res.value < best_dist_m) {
                    best_dist_m = *dist_res.value;
                    best_gt = &gt;
                }
            }

            if (best_gt == nullptr) {
                continue;
            }

            const QPointF t_px = proj.geoToScreen(t_geo);
            const QPointF g_px = proj.geoToScreen(sar::geo::GeoPoint{best_gt->lat_deg, best_gt->lon_deg});

            QPen error_pen(line_color, 1.5, Qt::DashLine);
            painter.setPen(error_pen);
            painter.setBrush(Qt::NoBrush);
            painter.drawLine(t_px, g_px);

            const QString dist_label = QStringLiteral("%1 m").arg(best_dist_m, 0, 'f', 1);
            const QPointF mid_px = (t_px + g_px) * 0.5;
            const double pill_w = std::max(34.0, label_fm.horizontalAdvance(dist_label) + 10.0);
            const double pill_h = 16.0;
            const QRectF pill_rect(mid_px.x() - pill_w * 0.5,
                                   mid_px.y() - pill_h * 0.5,
                                   pill_w,
                                   pill_h);

            painter.setPen(QPen(pill_border, 1.0));
            painter.setBrush(pill_bg);
            painter.drawRoundedRect(pill_rect, 2.0, 2.0);

            painter.setFont(label_font);
            painter.setPen(pill_text);
            painter.drawText(pill_rect, Qt::AlignCenter, dist_label);
        }

        // GT crosshairs + labels
        const QColor white(QStringLiteral("#FFFFFF"));
        const QColor dark_casing(QString::fromLatin1(kBgCanvas));
        for (const GroundTruthPoint& gt : gt_points) {
            if (!isFiniteCoordinate(gt.lat_deg, gt.lon_deg)) {
                continue;
            }
            const QPointF g_px = proj.geoToScreen(sar::geo::GeoPoint{gt.lat_deg, gt.lon_deg});

            painter.setPen(QPen(dark_casing, 3.2, Qt::SolidLine, Qt::RoundCap));
            painter.setBrush(Qt::NoBrush);
            painter.drawLine(QPointF(g_px.x() - 8.0, g_px.y()), QPointF(g_px.x() + 8.0, g_px.y()));
            painter.drawLine(QPointF(g_px.x(), g_px.y() - 8.0), QPointF(g_px.x(), g_px.y() + 8.0));
            painter.drawEllipse(g_px, 4.0, 4.0);

            painter.setPen(QPen(white, 1.6, Qt::SolidLine, Qt::RoundCap));
            painter.drawLine(QPointF(g_px.x() - 8.0, g_px.y()), QPointF(g_px.x() + 8.0, g_px.y()));
            painter.drawLine(QPointF(g_px.x(), g_px.y() - 8.0), QPointF(g_px.x(), g_px.y() + 8.0));
            painter.drawEllipse(g_px, 4.0, 4.0);

            const QString gt_text = gt.label.trimmed().isEmpty() ? QStringLiteral("GT") : gt.label.trimmed();
            const double lbl_w = std::max(24.0, label_fm.horizontalAdvance(gt_text) + 10.0);
            const double lbl_h = 16.0;
            const QRectF lbl_rect(g_px.x() + 11.0, g_px.y() - lbl_h * 0.5, lbl_w, lbl_h);

            painter.setPen(QPen(QColor(QString::fromLatin1(kTextMuted)), 1.0));
            painter.setBrush(QColor(14, 14, 14, 232));
            painter.drawRoundedRect(lbl_rect, 2.0, 2.0);

            painter.setFont(label_font);
            painter.setPen(white);
            painter.drawText(lbl_rect, Qt::AlignCenter, gt_text);
        }
    }

    // 2. Draw visible target pins, keeping the selected target on top
    QList<SarTarget> ordered_targets;
    ordered_targets.reserve(targets.size());
    const SarTarget* selected_ptr = nullptr;

    for (const SarTarget& target : targets) {
        if (hide_false_positives_ && target.operator_status == OperatorStatus::FalsePositive) {
            continue;
        }
        if (!isFiniteCoordinate(target.lat_deg, target.lon_deg)) {
            continue;
        }
        if (selected_target_id_.has_value() && *selected_target_id_ == target.target_id) {
            selected_ptr = &target;
        } else {
            ordered_targets.append(target);
        }
    }
    if (selected_ptr != nullptr) {
        ordered_targets.append(*selected_ptr);
    }

    painter.setFont(pin_font);
    for (const SarTarget& target : ordered_targets) {
        const QPointF pt = proj.geoToScreen(sar::geo::GeoPoint{target.lat_deg, target.lon_deg});
        const QString id_text = QStringLiteral("#%1").arg(target.target_id);
        const double badge_w = std::max(26.0, pin_fm.horizontalAdvance(id_text) + 12.0);
        constexpr double badge_h = 22.0;
        constexpr double radius = 11.0;
        const QRectF badge_rect(pt.x() - badge_w * 0.5, pt.y() - badge_h * 0.5, badge_w, badge_h);

        const bool is_selected =
            selected_target_id_.has_value() && *selected_target_id_ == target.target_id;
        if (is_selected) {
            painter.setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 2.0, Qt::SolidLine));
            painter.setBrush(Qt::NoBrush);
            painter.drawRoundedRect(badge_rect.adjusted(-3.5, -3.5, 3.5, 3.5),
                                    radius + 3.5,
                                    radius + 3.5);
        }

        QColor fill_color;
        QColor border_color;
        QColor text_color;
        Qt::PenStyle border_style = Qt::SolidLine;
        double border_width = 1.8;

        if (target.operator_status == OperatorStatus::FalsePositive) {
            fill_color = QColor(QStringLiteral("#141414"));
            border_color = QColor(QStringLiteral("#666666"));
            text_color = QColor(QString::fromLatin1(kTextMuted));
            border_style = Qt::DashLine;
            border_width = 1.5;
        } else if (target.has_vlm_assessment &&
                   target.vlm_assessment.triyaj == "kirmizi") {
            fill_color = QColor(QStringLiteral("#C83232"));
            border_color = QColor(QStringLiteral("#FF8A8A"));
            text_color = QColor(QStringLiteral("#FFFFFF"));
            border_width = 2.0;
        } else if (target.has_vlm_assessment &&
                   target.vlm_assessment.triyaj == "sari") {
            fill_color = QColor(QStringLiteral("#D49B1A"));
            border_color = QColor(QStringLiteral("#FFE082"));
            text_color = QColor(QStringLiteral("#141414"));
            border_width = 2.0;
        } else if (target.has_vlm_assessment &&
                   target.vlm_assessment.triyaj == "yesil") {
            fill_color = QColor(QStringLiteral("#2E8B57"));
            border_color = QColor(QStringLiteral("#8CE0B0"));
            text_color = QColor(QStringLiteral("#FFFFFF"));
            border_width = 2.0;
        } else {
            switch (target.operator_status) {
                case OperatorStatus::Pending:
                    fill_color = QColor(QString::fromLatin1(kBgCanvas));
                    border_color = QColor(QString::fromLatin1(kBadgeRed));
                    text_color = QColor(QStringLiteral("#FFFFFF"));
                    border_width = 2.0;
                    break;
                case OperatorStatus::Confirmed:
                    fill_color = QColor(QStringLiteral("#EAEAEA"));
                    border_color = QColor(QStringLiteral("#FFFFFF"));
                    text_color = QColor(QString::fromLatin1(kBgCanvas));
                    border_width = 1.8;
                    break;
                case OperatorStatus::FalsePositive:
                    fill_color = QColor(QStringLiteral("#141414"));
                    border_color = QColor(QStringLiteral("#666666"));
                    text_color = QColor(QString::fromLatin1(kTextMuted));
                    border_style = Qt::DashLine;
                    border_width = 1.5;
                    break;
            }
        }

        painter.setPen(QPen(border_color, border_width, border_style));
        painter.setBrush(fill_color);
        painter.drawRoundedRect(badge_rect, radius, radius);

        painter.setPen(text_color);
        painter.drawText(badge_rect, Qt::AlignCenter, id_text);
    }

    painter.restore();
}

bool DetectionPinOverlay::handleClick(const QPointF& screen_pos, const sar::geo::GeoPoint& geo_pos) {
    if (gt_pick_mode_) {
        setGtPickMode(false);
        emit gtLocationPicked(geo_pos.lat_deg, geo_pos.lon_deg);
        return true;
    }

    if (store_.isNull()) {
        return false;
    }

    const MapProjection proj = !map_widget_.isNull() ? map_widget_->currentProjection() : last_proj_;
    if (!proj.geoToScreen) {
        return false;
    }

    const QList<SarTarget> targets = store_->targets();
    std::optional<std::uint32_t> best_id;
    double best_dist_px = std::numeric_limits<double>::infinity();

    for (const SarTarget& target : targets) {
        if (hide_false_positives_ && target.operator_status == OperatorStatus::FalsePositive) {
            continue;
        }
        if (!isFiniteCoordinate(target.lat_deg, target.lon_deg)) {
            continue;
        }
        const QPointF pin_pt = proj.geoToScreen(sar::geo::GeoPoint{target.lat_deg, target.lon_deg});
        const double dist_px = std::hypot(pin_pt.x() - screen_pos.x(), pin_pt.y() - screen_pos.y());
        if (dist_px <= kHitRadiusPx && dist_px < best_dist_px) {
            best_dist_px = dist_px;
            best_id = target.target_id;
        }
    }

    if (!best_id.has_value()) {
        return false;
    }

    selected_target_id_ = best_id;
    triggerRefresh();
    emit targetClicked(*best_id);
    return true;
}

void DetectionPinOverlay::triggerRefresh() {
    if (!map_widget_.isNull()) {
        map_widget_->update();
    }
    emit overlayChanged();
}

void DetectionPinOverlay::updateMapCursor() {
    if (map_widget_.isNull()) {
        return;
    }
    if (gt_pick_mode_) {
        map_widget_->setCursor(Qt::CrossCursor);
    } else {
        map_widget_->setCursor(map_widget_->waypointEditMode() ? Qt::CrossCursor : Qt::OpenHandCursor);
    }
}

} // namespace sar::gcs
