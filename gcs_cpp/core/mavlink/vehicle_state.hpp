#pragma once

#include <cstdint>

#include <QHash>
#include <QString>

#include "sar_protocol/types.hpp"

namespace sar::gcs {

enum class ArduCopterMode : std::uint32_t {
    Stabilize = 0,
    AltHold = 2,
    Auto = 3,
    Guided = 4,
    Loiter = 5,
    Rtl = 6,
    Land = 9,
    PosHold = 16,
    Unknown = 0xFFFFFFFFU
};

[[nodiscard]] QString modeToString(std::uint32_t custom_mode);
[[nodiscard]] ArduCopterMode modeFromCustomMode(std::uint32_t custom_mode) noexcept;

enum class GpsFixType : std::uint8_t {
    NoGps = 0,
    NoFix = 1,
    Fix2D = 2,
    Fix3D = 3,
    Dgps = 4,
    RtkFloat = 5,
    RtkFixed = 6
};

[[nodiscard]] QString gpsFixToString(GpsFixType fix, std::uint8_t sats);

enum class LinkState : std::uint8_t {
    Disconnected = 0,
    Connecting = 1,
    Connected = 2,
    LinkLost = 3
};

[[nodiscard]] QString linkStateToString(LinkState state);

struct VehicleState {
    sar::geo::GeoPoint position{40.905125, 29.277744};
    double rel_alt_m{0.0};
    double amsl_alt_m{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};
    double yaw_deg{0.0};
    double groundspeed_mps{0.0};
    double airspeed_mps{0.0};
    double climbrate_mps{0.0};
    double battery_v{0.0};
    double battery_a{0.0};
    int battery_pct{-1};
    GpsFixType gps_fix{GpsFixType::NoGps};
    std::uint8_t satellites_visible{0};
    double gps_hdop{99.9};
    std::uint32_t custom_mode{0};
    ArduCopterMode flight_mode{ArduCopterMode::Stabilize};
    bool armed{false};
    bool failsafe_active{false};
    double packet_loss_pct{0.0};
    LinkState link_state{LinkState::Disconnected};
    QHash<quint32, double> msg_rates_hz;
};

struct StatusLogEntry {
    qint64 ts_ms{0};
    std::uint8_t severity{6};
    QString text;
};

} // namespace sar::gcs
