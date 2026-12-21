#include "core/mavlink/mission_planner.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <QStringList>

#include "sar_protocol/geo.hpp"

namespace sar::gcs {
namespace {

constexpr double kMetersPerDegLat = 111320.0;
constexpr quint16 kCmdWaypoint = 16;
constexpr quint16 kCmdRtl = 20;
constexpr quint16 kCmdLand = 21;
constexpr quint8 kFrameRelAltInt = 6;

void offsetMetersToLatLon(double center_lat,
                          double center_lon,
                          double east_m,
                          double north_m,
                          double& lat_out,
                          double& lon_out) noexcept {
    const double cos_lat = std::max(0.01, std::cos(center_lat * std::numbers::pi / 180.0));
    lat_out = center_lat + (north_m / kMetersPerDegLat);
    lon_out = center_lon + (east_m / (kMetersPerDegLat * cos_lat));
}

MissionItem makeNavItem(quint16 seq, quint16 cmd, double lat, double lon, float alt_m) {
    MissionItem item;
    item.seq = seq;
    item.command = cmd;
    item.frame = kFrameRelAltInt;
    item.lat = lat;
    item.lon = lon;
    item.alt_m = alt_m;
    item.param1 = 0.0f;
    item.param2 = 2.0f;
    item.param3 = 0.0f;
    item.param4 = 0.0f;
    item.current = (seq == 0);
    item.autocontinue = true;
    return item;
}

bool isCoordinateRequired(quint16 command) noexcept {
    return command != kCmdRtl;
}

} // namespace

QList<MissionItem> generateSarSurveyGrid(const SurveyGridParams& p) {
    const double width = std::max(10.0, std::abs(p.width_m));
    const double height = std::max(10.0, std::abs(p.height_m));
    const double spacing = std::max(3.0, std::abs(p.spacing_m));
    const float alt = static_cast<float>(std::max(3.0, p.altitude_m));

    const int lane_count = std::max(2, static_cast<int>(std::ceil(height / spacing)) + 1);
    const double actual_spacing = height / static_cast<double>(lane_count - 1);
    const double half_w = width * 0.5;
    const double half_h = height * 0.5;

    const double hdg_rad = p.heading_deg * std::numbers::pi / 180.0;
    const double cos_h = std::cos(hdg_rad);
    const double sin_h = std::sin(hdg_rad);

    QList<MissionItem> out;
    quint16 seq = 0;
    for (int i = 0; i < lane_count; ++i) {
        const double local_y = -half_h + static_cast<double>(i) * actual_spacing;
        const bool forward = (i % 2 == 0);
        const double x_start = forward ? -half_w : half_w;
        const double x_end = forward ? half_w : -half_w;

        for (const double lx : {x_start, x_end}) {
            // Rotate local (x=along-lane, y=cross-lane) by heading_deg clockwise from North
            const double east_m = lx * sin_h + local_y * cos_h;
            const double north_m = lx * cos_h - local_y * sin_h;
            double lat = 0.0;
            double lon = 0.0;
            offsetMetersToLatLon(p.center_lat, p.center_lon, east_m, north_m, lat, lon);
            out.append(makeNavItem(seq++, kCmdWaypoint, lat, lon, alt));
        }
    }

    if (p.include_rtl && !out.isEmpty()) {
        out.append(makeNavItem(seq++, kCmdRtl, 0.0, 0.0, alt));
    }
    return out;
}

QList<MissionItem> generateOrbitMission(const OrbitMissionParams& p) {
    const double radius = std::max(5.0, std::abs(p.radius_m));
    const float alt = static_cast<float>(std::max(3.0, p.altitude_m));
    const int pts = std::clamp(p.points, 4, 72);
    const double dir = p.clockwise ? 1.0 : -1.0;

    QList<MissionItem> out;
    quint16 seq = 0;
    for (int i = 0; i < pts; ++i) {
        const double theta = dir * (2.0 * std::numbers::pi * static_cast<double>(i)) / static_cast<double>(pts);
        const double east_m = radius * std::sin(theta);
        const double north_m = radius * std::cos(theta);
        double lat = 0.0;
        double lon = 0.0;
        offsetMetersToLatLon(p.center_lat, p.center_lon, east_m, north_m, lat, lon);
        out.append(makeNavItem(seq++, kCmdWaypoint, lat, lon, alt));
    }

    if (p.include_rtl && !out.isEmpty()) {
        out.append(makeNavItem(seq++, kCmdRtl, 0.0, 0.0, alt));
    }
    return out;
}

MissionValidationReport validateMission(const QList<MissionItem>& items,
                                        const GeofenceConfig& geofence,
                                        double cruise_speed_mps) {
    MissionValidationReport report;
    if (items.isEmpty()) {
        report.ok = false;
        report.errors.append(QStringLiteral("Görev listesi boş."));
        return report;
    }

    bool has_prev_coord = false;
    sar::geo::GeoPoint prev_pt{};
    double total_dist = 0.0;
    double max_alt = 0.0;

    for (int i = 0; i < items.size(); ++i) {
        const MissionItem& it = items.at(i);
        if (std::isfinite(it.alt_m)) {
            max_alt = std::max(max_alt, static_cast<double>(it.alt_m));
        }

        if (isCoordinateRequired(it.command)) {
            const bool valid_coord = std::isfinite(it.lat) && std::isfinite(it.lon) &&
                                     it.lat >= -90.0 && it.lat <= 90.0 &&
                                     it.lon >= -180.0 && it.lon <= 180.0 &&
                                     (std::abs(it.lat) > 1e-6 || std::abs(it.lon) > 1e-6);
            if (!valid_coord) {
                report.ok = false;
                report.errors.append(QStringLiteral("WP #%1 koordinatı geçersiz veya (0,0).").arg(i));
                continue;
            }
            const sar::geo::GeoPoint cur_pt{it.lat, it.lon};
            if (has_prev_coord) {
                const auto d = sar::geo::haversineDistanceMeters(prev_pt, cur_pt);
                if (d.ok() && std::isfinite(*d.value)) {
                    total_dist += *d.value;
                }
            }
            prev_pt = cur_pt;
            has_prev_coord = true;
        }
    }

    report.total_distance_m = total_dist;
    report.max_alt_m = max_alt;
    const double speed = std::max(0.5, cruise_speed_mps);
    report.est_duration_s = total_dist / speed;

    if (geofence.enabled && geofence.max_alt_m > 0.0 && max_alt > geofence.max_alt_m) {
        report.ok = false;
        report.errors.append(QStringLiteral("Maks. irtifa (%1 m) FENCE_ALT_MAX (%2 m) sınırını aşıyor.")
                                 .arg(max_alt, 0, 'f', 1)
                                 .arg(geofence.max_alt_m, 0, 'f', 1));
    }

    const quint16 last_cmd = items.last().command;
    if (last_cmd != kCmdRtl && last_cmd != kCmdLand) {
        report.warnings.append(QStringLiteral("Görev sonunda RTL veya LAND komutu yok."));
    }

    if (report.est_duration_s > 900.0) {
        report.warnings.append(QStringLiteral("Tahmini uçuş süresi 15 dk üzerinde (%1 dk).")
                                   .arg(report.est_duration_s / 60.0, 0, 'f', 1));
    }

    return report;
}

QString exportQgcWaypoints(const QList<MissionItem>& items) {
    QStringList lines;
    lines.append(QStringLiteral("QGC WPL 110"));
    for (int i = 0; i < items.size(); ++i) {
        const MissionItem& it = items.at(i);
        lines.append(QStringLiteral("%1\t%2\t%3\t%4\t%5\t%6\t%7\t%8\t%9\t%10\t%11\t%12")
                         .arg(i)
                         .arg(it.current ? 1 : 0)
                         .arg(it.frame)
                         .arg(it.command)
                         .arg(static_cast<double>(it.param1), 0, 'f', 6)
                         .arg(static_cast<double>(it.param2), 0, 'f', 6)
                         .arg(static_cast<double>(it.param3), 0, 'f', 6)
                         .arg(static_cast<double>(it.param4), 0, 'f', 6)
                         .arg(it.lat, 0, 'f', 7)
                         .arg(it.lon, 0, 'f', 7)
                         .arg(static_cast<double>(it.alt_m), 0, 'f', 2)
                         .arg(it.autocontinue ? 1 : 0));
    }
    return lines.join(QLatin1Char('\n')) + QLatin1Char('\n');
}

QList<MissionItem> parseQgcWaypoints(const QString& text) {
    QList<MissionItem> out;
    const QStringList lines = text.split(QLatin1Char('\n'));
    if (lines.isEmpty() || !lines.first().trimmed().startsWith(QStringLiteral("QGC WPL"))) {
        return out;
    }
    for (int i = 1; i < lines.size(); ++i) {
        const QString line = lines.at(i).trimmed();
        if (line.isEmpty()) {
            continue;
        }
        const QStringList parts = line.split(QLatin1Char('\t'));
        if (parts.size() < 12) {
            continue;
        }
        MissionItem it;
        it.seq = static_cast<quint16>(parts.at(0).toUInt());
        it.current = (parts.at(1).toInt() != 0);
        it.frame = static_cast<quint8>(parts.at(2).toUInt());
        it.command = static_cast<quint16>(parts.at(3).toUInt());
        it.param1 = parts.at(4).toFloat();
        it.param2 = parts.at(5).toFloat();
        it.param3 = parts.at(6).toFloat();
        it.param4 = parts.at(7).toFloat();
        it.lat = parts.at(8).toDouble();
        it.lon = parts.at(9).toDouble();
        it.alt_m = parts.at(10).toFloat();
        it.autocontinue = (parts.at(11).toInt() != 0);
        out.append(it);
    }
    return out;
}

} // namespace sar::gcs
