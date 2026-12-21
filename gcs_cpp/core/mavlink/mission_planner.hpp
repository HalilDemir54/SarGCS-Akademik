#pragma once

#include <QList>
#include <QString>
#include <QStringList>

#include "core/mavlink/mission_manager.hpp"

namespace sar::gcs {

struct SurveyGridParams {
    double center_lat{40.905125};
    double center_lon{29.277744};
    double width_m{100.0};
    double height_m{80.0};
    double spacing_m{15.0};
    double altitude_m{25.0};
    double heading_deg{0.0};
    bool include_rtl{true};
};

struct OrbitMissionParams {
    double center_lat{40.905125};
    double center_lon{29.277744};
    double radius_m{25.0};
    double altitude_m{25.0};
    int points{12};
    bool clockwise{true};
    bool include_rtl{true};
};

struct MissionValidationReport {
    bool ok{true};
    double total_distance_m{0.0};
    double est_duration_s{0.0};
    double max_alt_m{0.0};
    QStringList warnings;
    QStringList errors;
};

[[nodiscard]] QList<MissionItem> generateSarSurveyGrid(const SurveyGridParams& p);
[[nodiscard]] QList<MissionItem> generateOrbitMission(const OrbitMissionParams& p);

[[nodiscard]] MissionValidationReport validateMission(
    const QList<MissionItem>& items,
    const GeofenceConfig& geofence,
    double cruise_speed_mps = 5.0);

[[nodiscard]] QString exportQgcWaypoints(const QList<MissionItem>& items);
[[nodiscard]] QList<MissionItem> parseQgcWaypoints(const QString& text);

} // namespace sar::gcs
