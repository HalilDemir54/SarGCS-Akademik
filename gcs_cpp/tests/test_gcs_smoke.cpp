#include <type_traits>

#include <gtest/gtest.h>

#include "core/comms/transport.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/vehicle_state.hpp"

namespace {

using sar::gcs::ArduCopterMode;
using sar::gcs::GpsFixType;
using sar::gcs::IMavlinkTransport;
using sar::gcs::LinkState;
using sar::gcs::StatusLogEntry;
using sar::gcs::TransportConfig;
using sar::gcs::TransportType;
using sar::gcs::VehicleState;
using sar::gcs::gpsFixToString;
using sar::gcs::linkStateToString;
using sar::gcs::modeFromCustomMode;
using sar::gcs::modeToString;

TEST(GcsSmokeTest, MavlinkV2HeadersAvailable) {
    EXPECT_GE(MAVLINK_VERSION, 2);
}

TEST(GcsSmokeTest, ArduCopterModeMapping) {
    EXPECT_EQ(modeToString(0), QStringLiteral("STABILIZE"));
    EXPECT_EQ(modeToString(2), QStringLiteral("ALT_HOLD"));
    EXPECT_EQ(modeToString(3), QStringLiteral("AUTO"));
    EXPECT_EQ(modeToString(4), QStringLiteral("GUIDED"));
    EXPECT_EQ(modeToString(5), QStringLiteral("LOITER"));
    EXPECT_EQ(modeToString(6), QStringLiteral("RTL"));
    EXPECT_EQ(modeToString(9), QStringLiteral("LAND"));
    EXPECT_EQ(modeToString(16), QStringLiteral("POSHOLD"));
    EXPECT_EQ(modeToString(999), QStringLiteral("MODE_999"));

    EXPECT_EQ(modeFromCustomMode(0), ArduCopterMode::Stabilize);
    EXPECT_EQ(modeFromCustomMode(2), ArduCopterMode::AltHold);
    EXPECT_EQ(modeFromCustomMode(3), ArduCopterMode::Auto);
    EXPECT_EQ(modeFromCustomMode(4), ArduCopterMode::Guided);
    EXPECT_EQ(modeFromCustomMode(5), ArduCopterMode::Loiter);
    EXPECT_EQ(modeFromCustomMode(6), ArduCopterMode::Rtl);
    EXPECT_EQ(modeFromCustomMode(9), ArduCopterMode::Land);
    EXPECT_EQ(modeFromCustomMode(16), ArduCopterMode::PosHold);
    EXPECT_EQ(modeFromCustomMode(1234), ArduCopterMode::Unknown);
}

TEST(GcsSmokeTest, GpsFixAndLinkStateStrings) {
    EXPECT_EQ(gpsFixToString(GpsFixType::NoGps, 0), QStringLiteral("NO GPS"));
    EXPECT_EQ(gpsFixToString(GpsFixType::NoFix, 3), QStringLiteral("NO FIX"));
    EXPECT_EQ(gpsFixToString(GpsFixType::Fix2D, 5), QStringLiteral("2D FIX (5)"));
    EXPECT_EQ(gpsFixToString(GpsFixType::Fix3D, 12), QStringLiteral("3D FIX (12)"));
    EXPECT_EQ(gpsFixToString(GpsFixType::Dgps, 14), QStringLiteral("DGPS (14)"));
    EXPECT_EQ(gpsFixToString(GpsFixType::RtkFloat, 16), QStringLiteral("RTK FLOAT (16)"));
    EXPECT_EQ(gpsFixToString(GpsFixType::RtkFixed, 18), QStringLiteral("RTK FIXED (18)"));

    EXPECT_EQ(linkStateToString(LinkState::Disconnected), QStringLiteral("BAĞLI DEĞİL"));
    EXPECT_EQ(linkStateToString(LinkState::Connecting), QStringLiteral("BAĞLANIYOR..."));
    EXPECT_EQ(linkStateToString(LinkState::Connected), QStringLiteral("BAĞLI"));
    EXPECT_EQ(linkStateToString(LinkState::LinkLost), QStringLiteral("BAĞLANTI KOPTU"));
}

TEST(GcsSmokeTest, VehicleStateAndStatusLogDefaults) {
    const VehicleState state{};
    EXPECT_DOUBLE_EQ(state.position.lat_deg, 40.905125);
    EXPECT_DOUBLE_EQ(state.position.lon_deg, 29.277744);
    EXPECT_DOUBLE_EQ(state.rel_alt_m, 0.0);
    EXPECT_DOUBLE_EQ(state.amsl_alt_m, 0.0);
    EXPECT_DOUBLE_EQ(state.roll_deg, 0.0);
    EXPECT_DOUBLE_EQ(state.pitch_deg, 0.0);
    EXPECT_DOUBLE_EQ(state.yaw_deg, 0.0);
    EXPECT_DOUBLE_EQ(state.groundspeed_mps, 0.0);
    EXPECT_DOUBLE_EQ(state.airspeed_mps, 0.0);
    EXPECT_DOUBLE_EQ(state.climbrate_mps, 0.0);
    EXPECT_DOUBLE_EQ(state.battery_v, 0.0);
    EXPECT_DOUBLE_EQ(state.battery_a, 0.0);
    EXPECT_EQ(state.battery_pct, -1);
    EXPECT_EQ(state.gps_fix, GpsFixType::NoGps);
    EXPECT_EQ(state.satellites_visible, 0);
    EXPECT_DOUBLE_EQ(state.gps_hdop, 99.9);
    EXPECT_EQ(state.custom_mode, 0U);
    EXPECT_EQ(state.flight_mode, ArduCopterMode::Stabilize);
    EXPECT_FALSE(state.armed);
    EXPECT_FALSE(state.failsafe_active);
    EXPECT_DOUBLE_EQ(state.packet_loss_pct, 0.0);
    EXPECT_EQ(state.link_state, LinkState::Disconnected);
    EXPECT_TRUE(state.msg_rates_hz.isEmpty());

    const StatusLogEntry entry{};
    EXPECT_EQ(entry.ts_ms, 0);
    EXPECT_EQ(entry.severity, 6U);
    EXPECT_TRUE(entry.text.isEmpty());
}

TEST(GcsSmokeTest, TransportConfigDefaultsAndInterfaceContract) {
    const TransportConfig cfg{};
    EXPECT_EQ(cfg.type, TransportType::Udp);
    EXPECT_EQ(cfg.host, QStringLiteral("0.0.0.0"));
    EXPECT_EQ(cfg.local_port, 14550U);
    EXPECT_EQ(cfg.remote_port, 14550U);
    EXPECT_TRUE(cfg.serial_port_name.isEmpty());
    EXPECT_EQ(cfg.baud_rate, 115200);

    static_assert(std::is_base_of_v<QObject, IMavlinkTransport>);
    static_assert(std::is_abstract_v<IMavlinkTransport>);
}

} // namespace
