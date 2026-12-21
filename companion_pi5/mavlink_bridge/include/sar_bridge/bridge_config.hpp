#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "sar_protocol/error.hpp"

namespace sar::bridge {

struct BridgeConfig {
    std::string fc_uri{"serial://auto:115200"};
    std::string gcs_uri{"udp://127.0.0.1:14550"};
    std::string vision_uri{"udp://127.0.0.1:14540"};
    std::vector<std::string> extra_out_uris{};
    bool vision_read_only{true};
    std::uint16_t rpc_port{14542}; // 0 disables RPC server
    std::string rpc_bind_host{"127.0.0.1"};
    std::uint8_t companion_sysid{42};
    std::uint8_t companion_compid{191}; // MAV_COMP_ID_ONBOARD_COMPUTER
    bool enable_companion_heartbeat{true};
    std::uint32_t vehicle_watchdog_ms{3000};
    std::int64_t telemetry_max_staleness_ms{500};
    std::uint32_t duration_ms{0}; // 0 = run until signal
    bool verbose{false};
    bool show_help{false};
};

[[nodiscard]] sar::Result<BridgeConfig> loadBridgeConfigFile(const std::string& path);
[[nodiscard]] sar::Result<BridgeConfig> parseBridgeArgs(int argc, const char* const* argv);

} // namespace sar::bridge
