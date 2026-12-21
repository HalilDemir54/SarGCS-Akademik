#include "core/mavlink/vehicle_state.hpp"

namespace sar::gcs {

QString modeToString(std::uint32_t custom_mode) {
    switch (modeFromCustomMode(custom_mode)) {
        case ArduCopterMode::Stabilize:
            return QStringLiteral("STABILIZE");
        case ArduCopterMode::AltHold:
            return QStringLiteral("ALT_HOLD");
        case ArduCopterMode::Auto:
            return QStringLiteral("AUTO");
        case ArduCopterMode::Guided:
            return QStringLiteral("GUIDED");
        case ArduCopterMode::Loiter:
            return QStringLiteral("LOITER");
        case ArduCopterMode::Rtl:
            return QStringLiteral("RTL");
        case ArduCopterMode::Land:
            return QStringLiteral("LAND");
        case ArduCopterMode::PosHold:
            return QStringLiteral("POSHOLD");
        case ArduCopterMode::Unknown:
            break;
    }
    return QStringLiteral("MODE_%1").arg(custom_mode);
}

ArduCopterMode modeFromCustomMode(std::uint32_t custom_mode) noexcept {
    switch (custom_mode) {
        case 0:
            return ArduCopterMode::Stabilize;
        case 2:
            return ArduCopterMode::AltHold;
        case 3:
            return ArduCopterMode::Auto;
        case 4:
            return ArduCopterMode::Guided;
        case 5:
            return ArduCopterMode::Loiter;
        case 6:
            return ArduCopterMode::Rtl;
        case 9:
            return ArduCopterMode::Land;
        case 16:
            return ArduCopterMode::PosHold;
        default:
            return ArduCopterMode::Unknown;
    }
}

QString gpsFixToString(GpsFixType fix, std::uint8_t sats) {
    switch (fix) {
        case GpsFixType::NoGps:
            return QStringLiteral("NO GPS");
        case GpsFixType::NoFix:
            return QStringLiteral("NO FIX");
        case GpsFixType::Fix2D:
            return QStringLiteral("2D FIX (%1)").arg(sats);
        case GpsFixType::Fix3D:
            return QStringLiteral("3D FIX (%1)").arg(sats);
        case GpsFixType::Dgps:
            return QStringLiteral("DGPS (%1)").arg(sats);
        case GpsFixType::RtkFloat:
            return QStringLiteral("RTK FLOAT (%1)").arg(sats);
        case GpsFixType::RtkFixed:
            return QStringLiteral("RTK FIXED (%1)").arg(sats);
    }
    return QStringLiteral("NO GPS");
}

QString linkStateToString(LinkState state) {
    switch (state) {
        case LinkState::Disconnected:
            return QStringLiteral("BAĞLI DEĞİL");
        case LinkState::Connecting:
            return QStringLiteral("BAĞLANIYOR...");
        case LinkState::Connected:
            return QStringLiteral("BAĞLI");
        case LinkState::LinkLost:
            return QStringLiteral("BAĞLANTI KOPTU");
    }
    return QStringLiteral("BAĞLI DEĞİL");
}

} // namespace sar::gcs
