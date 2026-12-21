#include "ui/pfd_hud_widget.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QPolygonF>
#include <QRectF>

#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

constexpr double kPi = 3.14159265358979323846;

double sanitizeFinite(double value, double fallback = 0.0) noexcept {
    return std::isfinite(value) ? value : fallback;
}

double wrapDegrees360(double deg) noexcept {
    double wrapped = std::fmod(deg, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    return wrapped;
}

QString resolveFlightModeText(const VehicleState& state) {
    if (modeFromCustomMode(state.custom_mode) != ArduCopterMode::Unknown) {
        return modeToString(state.custom_mode);
    }
    if (state.flight_mode != ArduCopterMode::Unknown) {
        return modeToString(static_cast<std::uint32_t>(state.flight_mode));
    }
    return modeToString(state.custom_mode);
}

QString cardinalLabel(int deg_mod_360) {
    switch (deg_mod_360) {
        case 0:
            return QStringLiteral("N");
        case 45:
            return QStringLiteral("NE");
        case 90:
            return QStringLiteral("E");
        case 135:
            return QStringLiteral("SE");
        case 180:
            return QStringLiteral("S");
        case 225:
            return QStringLiteral("SW");
        case 270:
            return QStringLiteral("W");
        case 315:
            return QStringLiteral("NW");
        default:
            return QString::number(deg_mod_360);
    }
}

void drawPill(QPainter& painter,
              const QRectF& rect,
              const QColor& bg,
              const QColor& border,
              const QString& text,
              const QColor& text_color,
              const QFont& font) {
    painter.save();
    painter.setPen(QPen(border, 1.0));
    painter.setBrush(bg);
    painter.drawRoundedRect(rect, 2.0, 2.0);
    painter.setPen(text_color);
    painter.setFont(font);
    painter.drawText(rect, Qt::AlignCenter, text);
    painter.restore();
}

void drawHorizonAndPitchLadder(QPainter& painter,
                               const QRectF& horizon_rect,
                               double roll_deg,
                               double pitch_deg) {
    painter.save();
    painter.setClipRect(horizon_rect);

    const QPointF center = horizon_rect.center();
    const double px_per_deg = horizon_rect.height() / 55.0;
    const double clamped_pitch = std::clamp(pitch_deg, -85.0, 85.0);
    const double diag = std::hypot(horizon_rect.width(), horizon_rect.height()) * 1.5;

    painter.translate(center);
    painter.rotate(-roll_deg);
    painter.translate(0.0, clamped_pitch * px_per_deg);

    // Grayscale engineering horizon: Sky (#343434) and Ground (#171717)
    painter.fillRect(QRectF(-diag, -diag, diag * 2.0, diag), QColor(QStringLiteral("#343434")));
    painter.fillRect(QRectF(-diag, 0.0, diag * 2.0, diag), QColor(QStringLiteral("#171717")));

    // Horizon line
    painter.setPen(QPen(QColor(QStringLiteral("#FFFFFF")), 2.0));
    painter.drawLine(QPointF(-diag, 0.0), QPointF(diag, 0.0));

    // Pitch ladder (±10°, ±20° with ±5° minor ticks)
    QFont pitch_font = painter.font();
    pitch_font.setPixelSize(10);
    pitch_font.setBold(true);
    painter.setFont(pitch_font);

    const QPen ladder_pen(QColor(QStringLiteral("#EAEAEA")), 1.4);
    const QPen minor_pen(QColor(220, 220, 220, 175), 1.0, Qt::DashLine);

    for (int deg : {-20, -10, 10, 20}) {
        const double y = -static_cast<double>(deg) * px_per_deg;
        const double half_w = (std::abs(deg) == 20) ? 34.0 : 26.0;
        const double gap = 10.0;
        const double tick_dir = (deg > 0) ? 5.0 : -5.0;

        painter.setPen(ladder_pen);
        painter.drawLine(QPointF(-half_w, y), QPointF(-gap, y));
        painter.drawLine(QPointF(gap, y), QPointF(half_w, y));
        painter.drawLine(QPointF(-half_w, y), QPointF(-half_w, y + tick_dir));
        painter.drawLine(QPointF(half_w, y), QPointF(half_w, y + tick_dir));

        const QString label = QString::number(std::abs(deg));
        painter.drawText(QRectF(-half_w - 22.0, y - 7.0, 20.0, 14.0), Qt::AlignRight | Qt::AlignVCenter, label);
        painter.drawText(QRectF(half_w + 2.0, y - 7.0, 20.0, 14.0), Qt::AlignLeft | Qt::AlignVCenter, label);
    }

    for (int deg : {-15, -5, 5, 15}) {
        const double y = -static_cast<double>(deg) * px_per_deg;
        painter.setPen(minor_pen);
        painter.drawLine(QPointF(-14.0, y), QPointF(-6.0, y));
        painter.drawLine(QPointF(6.0, y), QPointF(14.0, y));
    }

    painter.restore();
}

void drawBankArcAndReticle(QPainter& painter, const QRectF& horizon_rect, double roll_deg) {
    painter.save();
    painter.setClipRect(horizon_rect);

    const QPointF center = horizon_rect.center();
    const double arc_radius = std::min(horizon_rect.width(), horizon_rect.height()) * 0.36;

    // Bank angle scale arc at top (±15°, ±30°, ±45°, 0° apex)
    const QColor white(QString::fromLatin1(kTextPrimary));
    painter.setPen(QPen(white, 1.4));

    const QRectF arc_rect(center.x() - arc_radius,
                          center.y() - arc_radius,
                          arc_radius * 2.0,
                          arc_radius * 2.0);
    // Qt angles: 90 deg is top (12 o'clock)
    painter.drawArc(arc_rect, (90 - 45) * 16, 90 * 16);

    for (int bank : {-45, -30, -15, 0, 15, 30, 45}) {
        const double rad = static_cast<double>(bank) * kPi / 180.0;
        const double inner = arc_radius;
        const double outer = arc_radius + ((bank == 0 || std::abs(bank) == 30) ? 7.0 : 5.0);
        const QPointF p1(center.x() + inner * std::sin(rad), center.y() - inner * std::cos(rad));
        const QPointF p2(center.x() + outer * std::sin(rad), center.y() - outer * std::cos(rad));
        painter.drawLine(p1, p2);
    }

    // Fixed apex triangle at 0 deg
    const QPointF apex_tip(center.x(), center.y() - arc_radius - 1.0);
    QPolygonF apex_poly;
    apex_poly << apex_tip
              << QPointF(apex_tip.x() - 4.5, apex_tip.y() - 7.0)
              << QPointF(apex_tip.x() + 4.5, apex_tip.y() - 7.0);
    painter.setBrush(white);
    painter.drawPolygon(apex_poly);

    // Rotating roll pointer triangle
    painter.save();
    painter.translate(center);
    painter.rotate(-std::clamp(roll_deg, -60.0, 60.0));
    QPolygonF pointer;
    pointer << QPointF(0.0, -arc_radius + 2.0)
            << QPointF(-4.5, -arc_radius + 9.0)
            << QPointF(4.5, -arc_radius + 9.0);
    painter.setBrush(QColor(QStringLiteral("#FFFFFF")));
    painter.setPen(QPen(QColor(QStringLiteral("#0A0A0A")), 1.1));
    painter.drawPolygon(pointer);
    painter.restore();

    // Fixed center monochrome boresight reticle with dark casing
    const QColor casing_color(QStringLiteral("#0A0A0A"));
    const QColor reticle_color(QStringLiteral("#FFFFFF"));
    painter.setPen(QPen(casing_color, 3.6));
    painter.drawLine(QPointF(center.x() - 24.0, center.y()), QPointF(center.x() - 9.0, center.y()));
    painter.drawLine(QPointF(center.x() - 9.0, center.y()), QPointF(center.x() - 9.0, center.y() + 5.0));
    painter.drawLine(QPointF(center.x() + 9.0, center.y()), QPointF(center.x() + 24.0, center.y()));
    painter.drawLine(QPointF(center.x() + 9.0, center.y()), QPointF(center.x() + 9.0, center.y() + 5.0));

    painter.setPen(QPen(reticle_color, 2.0));
    painter.drawLine(QPointF(center.x() - 24.0, center.y()), QPointF(center.x() - 9.0, center.y()));
    painter.drawLine(QPointF(center.x() - 9.0, center.y()), QPointF(center.x() - 9.0, center.y() + 5.0));
    painter.drawLine(QPointF(center.x() + 9.0, center.y()), QPointF(center.x() + 24.0, center.y()));
    painter.drawLine(QPointF(center.x() + 9.0, center.y()), QPointF(center.x() + 9.0, center.y() + 5.0));
    painter.setPen(QPen(casing_color, 1.0));
    painter.setBrush(reticle_color);
    painter.drawEllipse(center, 2.6, 2.6);

    painter.restore();
}

void drawHeadingTape(QPainter& painter, const QRectF& compass_rect, double yaw_deg) {
    painter.save();
    painter.setClipRect(compass_rect);
    painter.fillRect(compass_rect, QColor(13, 13, 13, 225));
    painter.setPen(QPen(QColor(QString::fromLatin1(kBorder)), 1.0));
    painter.drawLine(compass_rect.bottomLeft(), compass_rect.bottomRight());

    const double heading = wrapDegrees360(yaw_deg);
    const double px_per_deg = compass_rect.width() / 90.0;
    const double center_x = compass_rect.center().x();

    QFont font = painter.font();
    font.setPixelSize(10);
    font.setBold(true);
    painter.setFont(font);

    const int start_tick = static_cast<int>(std::floor((heading - 50.0) / 15.0)) * 15;
    const int end_tick = static_cast<int>(std::ceil((heading + 50.0) / 15.0)) * 15;

    for (int deg = start_tick; deg <= end_tick; deg += 15) {
        const double x = center_x + (static_cast<double>(deg) - heading) * px_per_deg;
        if (x < compass_rect.left() - 15.0 || x > compass_rect.right() + 15.0) {
            continue;
        }
        const int norm = ((deg % 360) + 360) % 360;
        const bool is_cardinal = (norm % 90 == 0);
        const bool is_intercardinal = (norm % 45 == 0);

        painter.setPen(QPen(QColor(QString::fromLatin1(is_cardinal ? kTextPrimary : kTextMuted)), 1.2));
        const double tick_h = is_cardinal ? 7.0 : 4.5;
        painter.drawLine(QPointF(x, compass_rect.bottom() - tick_h), QPointF(x, compass_rect.bottom()));

        if (is_intercardinal || norm % 30 == 0) {
            const QString txt = cardinalLabel(norm);
            painter.setPen(QColor(QString::fromLatin1(is_cardinal ? kTextPrimary : kTextMuted)));
            painter.drawText(QRectF(x - 16.0, compass_rect.top() + 2.0, 32.0, 14.0), Qt::AlignCenter, txt);
        }
    }

    // Centered digital heading box
    const QRectF box_rect(center_x - 24.0, compass_rect.top() + 2.0, 48.0, compass_rect.height() - 5.0);
    painter.setPen(QPen(QColor(QStringLiteral("#D4D4D4")), 1.1));
    painter.setBrush(QColor(QString::fromLatin1(kBgPanel)));
    painter.drawRoundedRect(box_rect, 2.0, 2.0);
    painter.setPen(QColor(QString::fromLatin1(kTextPrimary)));
    const int hdg_int = static_cast<int>(std::lround(heading)) % 360;
    painter.drawText(box_rect, Qt::AlignCenter, QStringLiteral("%1°").arg(hdg_int, 3, 10, QLatin1Char('0')));

    painter.restore();
}

void drawGroundspeedTape(QPainter& painter, const QRectF& tape_rect, double groundspeed_mps) {
    painter.save();
    painter.setClipRect(tape_rect);
    painter.fillRect(tape_rect, QColor(13, 13, 13, 215));
    painter.setPen(QPen(QColor(QString::fromLatin1(kBorder)), 1.0));
    painter.drawLine(tape_rect.topRight(), tape_rect.bottomRight());

    const double speed = std::max(0.0, groundspeed_mps);
    const double px_per_unit = tape_rect.height() / 16.0;
    const double center_y = tape_rect.center().y();

    QFont font = painter.font();
    font.setPixelSize(9);
    painter.setFont(font);

    const int min_tick = std::max(0, static_cast<int>(std::floor((speed - 9.0) / 2.0)) * 2);
    const int max_tick = static_cast<int>(std::ceil(speed + 9.0));
    for (int v = min_tick; v <= max_tick; v += 2) {
        const double y = center_y - (static_cast<double>(v) - speed) * px_per_unit;
        painter.setPen(QPen(QColor(QString::fromLatin1(kTextMuted)), 1.0));
        painter.drawLine(QPointF(tape_rect.right() - 7.0, y), QPointF(tape_rect.right(), y));
        painter.drawText(QRectF(tape_rect.left() + 2.0, y - 7.0, tape_rect.width() - 11.0, 14.0),
                         Qt::AlignRight | Qt::AlignVCenter,
                         QString::number(v));
    }

    // Center readout box
    const QRectF box_rect(tape_rect.left() + 2.0, center_y - 16.0, tape_rect.width() - 4.0, 32.0);
    painter.setPen(QPen(QColor(QStringLiteral("#D4D4D4")), 1.1));
    painter.setBrush(QColor(QString::fromLatin1(kBgPanel)));
    painter.drawRoundedRect(box_rect, 2.0, 2.0);

    font.setPixelSize(11);
    font.setBold(true);
    painter.setFont(font);
    painter.setPen(QColor(QString::fromLatin1(kTextPrimary)));
    painter.drawText(QRectF(box_rect.left(), box_rect.top() + 2.0, box_rect.width(), 15.0),
                     Qt::AlignCenter,
                     QString::number(speed, 'f', 1));
    font.setPixelSize(8);
    font.setBold(false);
    painter.setFont(font);
    painter.setPen(QColor(QString::fromLatin1(kTextMuted)));
    painter.drawText(QRectF(box_rect.left(), box_rect.top() + 16.0, box_rect.width(), 12.0),
                     Qt::AlignCenter,
                     QStringLiteral("m/s"));

    painter.restore();
}

void drawAltitudeTape(QPainter& painter,
                      const QRectF& tape_rect,
                      double rel_alt_m,
                      double climbrate_mps) {
    painter.save();
    painter.setClipRect(tape_rect);
    painter.fillRect(tape_rect, QColor(13, 13, 13, 215));
    painter.setPen(QPen(QColor(QString::fromLatin1(kBorder)), 1.0));
    painter.drawLine(tape_rect.topLeft(), tape_rect.bottomLeft());

    const double px_per_m = tape_rect.height() / 40.0;
    const double center_y = tape_rect.center().y();

    QFont font = painter.font();
    font.setPixelSize(9);
    painter.setFont(font);

    const int start_alt = static_cast<int>(std::floor((rel_alt_m - 22.0) / 5.0)) * 5;
    const int end_alt = static_cast<int>(std::ceil((rel_alt_m + 22.0) / 5.0)) * 5;
    for (int alt = start_alt; alt <= end_alt; alt += 5) {
        const double y = center_y - (static_cast<double>(alt) - rel_alt_m) * px_per_m;
        painter.setPen(QPen(QColor(QString::fromLatin1(kTextMuted)), 1.0));
        painter.drawLine(QPointF(tape_rect.left(), y), QPointF(tape_rect.left() + 7.0, y));
        painter.drawText(QRectF(tape_rect.left() + 10.0, y - 7.0, tape_rect.width() - 18.0, 14.0),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QString::number(alt));
    }

    // Vertical climb indicator bar along far right edge
    const double vsi_clamped = std::clamp(climbrate_mps, -5.0, 5.0);
    const double vsi_h = (vsi_clamped / 5.0) * (tape_rect.height() * 0.35);
    const QColor vsi_color(QString::fromLatin1(climbrate_mps >= 0.0 ? kTextPrimary : kTextMuted));
    if (std::abs(vsi_h) > 1.0) {
        const double top_y = (vsi_h > 0.0) ? (center_y - vsi_h) : center_y;
        painter.fillRect(QRectF(tape_rect.right() - 4.0, top_y, 3.0, std::abs(vsi_h)), vsi_color);
    }

    // Center altitude box
    const QRectF box_rect(tape_rect.left() + 2.0, center_y - 21.0, tape_rect.width() - 7.0, 42.0);
    painter.setPen(QPen(QColor(QStringLiteral("#D4D4D4")), 1.1));
    painter.setBrush(QColor(QString::fromLatin1(kBgPanel)));
    painter.drawRoundedRect(box_rect, 2.0, 2.0);

    font.setPixelSize(11);
    font.setBold(true);
    painter.setFont(font);
    painter.setPen(QColor(QString::fromLatin1(kTextPrimary)));
    painter.drawText(QRectF(box_rect.left(), box_rect.top() + 2.0, box_rect.width(), 15.0),
                     Qt::AlignCenter,
                     QString::number(rel_alt_m, 'f', 1));

    font.setPixelSize(8);
    font.setBold(false);
    painter.setFont(font);
    painter.setPen(QColor(QString::fromLatin1(kTextMuted)));
    painter.drawText(QRectF(box_rect.left(), box_rect.top() + 16.0, box_rect.width(), 11.0),
                     Qt::AlignCenter,
                     QStringLiteral("m AGL"));

    painter.setPen(vsi_color);
    const QString vsi_sign = (climbrate_mps >= 0.0) ? QStringLiteral("+") : QString();
    painter.drawText(QRectF(box_rect.left(), box_rect.top() + 27.0, box_rect.width(), 12.0),
                     Qt::AlignCenter,
                     QStringLiteral("%1%2 m/s").arg(vsi_sign).arg(climbrate_mps, 0, 'f', 1));

    painter.restore();
}

} // namespace

PfdHudWidget::PfdHudWidget(QWidget* parent)
    : QWidget(parent) {
    setMinimumSize(minimumSizeHint());
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

void PfdHudWidget::setVehicleState(const VehicleState& state) {
    state_ = state;
    update();
}

void PfdHudWidget::setLinkState(LinkState link_state) {
    link_state_ = link_state;
    update();
}

const VehicleState& PfdHudWidget::vehicleState() const noexcept {
    return state_;
}

LinkState PfdHudWidget::linkState() const noexcept {
    return link_state_;
}

QSize PfdHudWidget::minimumSizeHint() const {
    return QSize(260, 220);
}

QSize PfdHudWidget::sizeHint() const {
    return QSize(360, 260);
}

void PfdHudWidget::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    const QRectF outer = QRectF(rect()).adjusted(1.0, 1.0, -1.0, -1.0);
    QPainterPath clip_path;
    clip_path.addRoundedRect(outer, 2.0, 2.0);
    painter.setClipPath(clip_path);
    painter.fillRect(outer, QColor(QString::fromLatin1(kBgCanvas)));

    const double roll_deg = sanitizeFinite(state_.roll_deg, 0.0);
    const double pitch_deg = sanitizeFinite(state_.pitch_deg, 0.0);
    const double yaw_deg = sanitizeFinite(state_.yaw_deg, 0.0);
    const double groundspeed_mps = sanitizeFinite(state_.groundspeed_mps, 0.0);
    const double rel_alt_m = sanitizeFinite(state_.rel_alt_m, 0.0);
    const double climbrate_mps = sanitizeFinite(state_.climbrate_mps, 0.0);
    const double battery_v = sanitizeFinite(state_.battery_v, 0.0);

    const double compass_h = 28.0;
    const double bottom_bar_h = 28.0;
    const double tape_w = std::clamp(outer.width() * 0.16, 48.0, 66.0);

    const QRectF compass_rect(outer.left(), outer.top(), outer.width(), compass_h);
    const QRectF left_tape(outer.left(), compass_rect.bottom(), tape_w, outer.height() - compass_h - bottom_bar_h);
    const QRectF right_tape(outer.right() - tape_w, compass_rect.bottom(), tape_w, outer.height() - compass_h - bottom_bar_h);
    const QRectF horizon_rect(left_tape.right(), compass_rect.bottom(),
                              std::max(10.0, right_tape.left() - left_tape.right()),
                              outer.height() - compass_h - bottom_bar_h);
    const QRectF bottom_bar(outer.left(), outer.bottom() - bottom_bar_h, outer.width(), bottom_bar_h);

    drawHorizonAndPitchLadder(painter, horizon_rect, roll_deg, pitch_deg);
    drawBankArcAndReticle(painter, horizon_rect, roll_deg);
    drawHeadingTape(painter, compass_rect, yaw_deg);
    drawGroundspeedTape(painter, left_tape, groundspeed_mps);
    drawAltitudeTape(painter, right_tape, rel_alt_m, climbrate_mps);

    // Bottom status bar (flight mode, ARMED/DISARMED, battery)
    painter.fillRect(bottom_bar, QColor(QString::fromLatin1(kBgPanel)));
    painter.setPen(QPen(QColor(QString::fromLatin1(kBorder)), 1.0));
    painter.drawLine(bottom_bar.topLeft(), bottom_bar.topRight());

    QFont pill_font = painter.font();
    pill_font.setPixelSize(10);
    pill_font.setBold(true);

    const double margin = 6.0;
    const double gap = 4.0;
    const double avail_w = std::max(120.0, bottom_bar.width() - 2.0 * margin - 2.0 * gap);
    const double mode_w = std::clamp(avail_w * 0.34, 64.0, 96.0);
    const double armed_w = std::clamp(avail_w * 0.30, 62.0, 84.0);
    const double bat_w = std::clamp(avail_w - mode_w - armed_w, 60.0, 114.0);

    const QString mode_text = resolveFlightModeText(state_);
    const bool is_rtl_or_land =
        (state_.flight_mode == ArduCopterMode::Rtl || state_.flight_mode == ArduCopterMode::Land);
    const QColor mode_border(QString::fromLatin1(is_rtl_or_land ? kTextPrimary : kBorder));
    const QColor mode_bg = is_rtl_or_land ? QColor(42, 42, 42, 230) : QColor(28, 28, 28, 230);
    drawPill(painter,
             QRectF(bottom_bar.left() + margin, bottom_bar.top() + 4.0, mode_w, 20.0),
             mode_bg,
             mode_border,
             mode_text,
             QColor(QString::fromLatin1(kTextPrimary)),
             pill_font);

    const QString armed_text = state_.armed ? QStringLiteral("ARMED") : QStringLiteral("DISARMED");
    const QColor armed_border = state_.armed ? QColor(QString::fromLatin1(kBadgeRed))
                                             : QColor(QStringLiteral("#3C3C3C"));
    const QColor armed_bg = state_.armed ? QColor(158, 47, 47, 175) : QColor(24, 24, 24, 230);
    drawPill(painter,
             QRectF(bottom_bar.left() + margin + mode_w + gap, bottom_bar.top() + 4.0, armed_w, 20.0),
             armed_bg,
             armed_border,
             armed_text,
             state_.armed ? QColor(QStringLiteral("#FFFFFF")) : QColor(QString::fromLatin1(kTextMuted)),
             pill_font);

    const QString bat_pct_text = (state_.battery_pct >= 0)
                                     ? QStringLiteral("%1%").arg(state_.battery_pct)
                                     : QStringLiteral("--%");
    const QString bat_text = QStringLiteral("%1 | %2 V").arg(bat_pct_text).arg(battery_v, 0, 'f', 1);
    const bool low_bat = (state_.battery_pct >= 0 && state_.battery_pct <= 20);
    drawPill(painter,
             QRectF(bottom_bar.right() - margin - bat_w, bottom_bar.top() + 4.0, bat_w, 20.0),
             low_bat ? QColor(158, 47, 47, 150) : QColor(22, 22, 22, 230),
             QColor(QString::fromLatin1(low_bat ? kBadgeRed : kBorder)),
             bat_text,
             QColor(QString::fromLatin1(kTextPrimary)),
             pill_font);

    // Link state overlay banners / pills
    if (link_state_ == LinkState::LinkLost) {
        const QRectF banner(horizon_rect.left() + 8.0,
                            horizon_rect.top() + 10.0,
                            std::max(40.0, horizon_rect.width() - 16.0),
                            28.0);
        pill_font.setPixelSize(11);
        drawPill(painter,
                 banner,
                 QColor(158, 47, 47, 232),
                 QColor(QString::fromLatin1(kBadgeRed)),
                 QStringLiteral("BAĞLANTI KOPTU (LINK LOST)"),
                 QColor(QStringLiteral("#FFFFFF")),
                 pill_font);
    } else if (link_state_ == LinkState::Disconnected) {
        const QRectF pill(horizon_rect.center().x() - 92.0, horizon_rect.bottom() - 32.0, 184.0, 22.0);
        pill_font.setPixelSize(10);
        drawPill(painter,
                 pill,
                 QColor(14, 14, 14, 225),
                 QColor(QString::fromLatin1(kBorder)),
                 QStringLiteral("BEKLENİYOR / BAĞLI DEĞİL"),
                 QColor(QString::fromLatin1(kTextMuted)),
                 pill_font);
    } else if (link_state_ == LinkState::Connecting) {
        const QRectF pill(horizon_rect.center().x() - 68.0, horizon_rect.bottom() - 32.0, 136.0, 22.0);
        pill_font.setPixelSize(10);
        drawPill(painter,
                 pill,
                 QColor(34, 34, 34, 230),
                 QColor(QStringLiteral("#B0B0B0")),
                 QStringLiteral("BAĞLANIYOR..."),
                 QColor(QStringLiteral("#FFFFFF")),
                 pill_font);
    }

    // Outer frame border
    painter.setClipping(false);
    painter.setPen(QPen(QColor(QString::fromLatin1(kBorder)), 1.0));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(outer, 2.0, 2.0);
}

} // namespace sar::gcs
