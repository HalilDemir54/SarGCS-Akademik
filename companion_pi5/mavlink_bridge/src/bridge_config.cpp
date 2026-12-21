#include "sar_bridge/bridge_config.hpp"

#include <cctype>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "sar_bridge/link_uri.hpp"

namespace sar::bridge {
namespace {

using Json = nlohmann::json;

[[nodiscard]] bool parseCliUint64(std::string_view sv, std::uint64_t& out) noexcept {
    if (sv.empty()) {
        return false;
    }
    for (const char ch : sv) {
        if (std::isdigit(static_cast<unsigned char>(ch)) == 0) {
            return false;
        }
    }
    std::uint64_t parsed = 0;
    const auto* begin = sv.data();
    const auto* end = sv.data() + sv.size();
    const auto [ptr, ec] = std::from_chars(begin, end, parsed);
    if (ec != std::errc{} || ptr != end) {
        return false;
    }
    out = parsed;
    return true;
}

[[nodiscard]] sar::Result<std::uint64_t> parseJsonUintRange(const Json& obj,
                                                            std::string_view key,
                                                            std::uint64_t min_val,
                                                            std::uint64_t max_val) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return sar::Result<std::uint64_t>::makeErr(sar::ErrorCode::MissingRequiredField,
                                                   "Missing key: " + k);
    }
    const Json& val = obj[k];
    if (!val.is_number_integer() || val.is_boolean()) {
        return sar::Result<std::uint64_t>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                   "Field must be an integer: " + k);
    }

    std::uint64_t parsed = 0;
    if (val.is_number_unsigned()) {
        parsed = val.get<std::uint64_t>();
    } else {
        const std::int64_t signed_val = val.get<std::int64_t>();
        if (signed_val < 0) {
            return sar::Result<std::uint64_t>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Field cannot be negative: " + k);
        }
        parsed = static_cast<std::uint64_t>(signed_val);
    }

    if (parsed < min_val || parsed > max_val) {
        return sar::Result<std::uint64_t>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "Field out of range [" + std::to_string(min_val) + ", " +
                std::to_string(max_val) + "]: " + k);
    }
    return sar::Result<std::uint64_t>::makeOk(parsed);
}

[[nodiscard]] sar::Result<std::int64_t> parseJsonInt64Range(const Json& obj,
                                                            std::string_view key,
                                                            std::int64_t min_val,
                                                            std::int64_t max_val) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return sar::Result<std::int64_t>::makeErr(sar::ErrorCode::MissingRequiredField,
                                                  "Missing key: " + k);
    }
    const Json& val = obj[k];
    if (!val.is_number_integer() || val.is_boolean()) {
        return sar::Result<std::int64_t>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Field must be an integer: " + k);
    }

    std::int64_t parsed = 0;
    if (val.is_number_unsigned()) {
        const std::uint64_t uval = val.get<std::uint64_t>();
        if (uval > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return sar::Result<std::int64_t>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "Integer overflow in field: " + k);
        }
        parsed = static_cast<std::int64_t>(uval);
    } else {
        parsed = val.get<std::int64_t>();
    }

    if (parsed < min_val || parsed > max_val) {
        return sar::Result<std::int64_t>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "Field out of range: " + k);
    }
    return sar::Result<std::int64_t>::makeOk(parsed);
}

[[nodiscard]] sar::Result<std::string> readJsonString(const Json& obj, std::string_view key) {
    const std::string k(key);
    const Json& val = obj[k];
    if (!val.is_string()) {
        return sar::Result<std::string>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                 "Field must be a string: " + k);
    }
    return sar::Result<std::string>::makeOk(val.get<std::string>());
}

[[nodiscard]] sar::Result<bool> readJsonBool(const Json& obj, std::string_view key) {
    const std::string k(key);
    const Json& val = obj[k];
    if (!val.is_boolean()) {
        return sar::Result<bool>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                          "Field must be a boolean: " + k);
    }
    return sar::Result<bool>::makeOk(val.get<bool>());
}

[[nodiscard]] sar::Result<BridgeConfig> validateBridgeConfig(BridgeConfig cfg) {
    if (cfg.fc_uri.empty()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "fc_uri cannot be empty");
    }
    if (const auto r = parseLinkUri(cfg.fc_uri); !r.ok()) {
        return sar::Result<BridgeConfig>::makeErr(r.error.code,
                                                  "Invalid fc_uri: " + r.error.message);
    }

    if (cfg.gcs_uri.empty()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "gcs_uri cannot be empty");
    }
    if (const auto r = parseLinkUri(cfg.gcs_uri); !r.ok()) {
        return sar::Result<BridgeConfig>::makeErr(r.error.code,
                                                  "Invalid gcs_uri: " + r.error.message);
    }

    if (!cfg.vision_uri.empty()) {
        if (const auto r = parseLinkUri(cfg.vision_uri); !r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code,
                                                      "Invalid vision_uri: " + r.error.message);
        }
    }

    for (std::size_t i = 0; i < cfg.extra_out_uris.size(); ++i) {
        if (cfg.extra_out_uris[i].empty()) {
            return sar::Result<BridgeConfig>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "extra_out_uris[" + std::to_string(i) + "] cannot be empty");
        }
        if (const auto r = parseLinkUri(cfg.extra_out_uris[i]); !r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(
                r.error.code,
                "Invalid extra_out_uris[" + std::to_string(i) + "]: " + r.error.message);
        }
    }

    if (cfg.rpc_port > 0 && cfg.rpc_bind_host.empty()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "rpc_bind_host cannot be empty when rpc_port > 0");
    }

    if (cfg.companion_sysid == 0) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "companion_sysid must be in 1..255");
    }

    if (cfg.companion_compid == 0) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "companion_compid must be in 1..255");
    }

    if (cfg.telemetry_max_staleness_ms <= 0) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "telemetry_max_staleness_ms must be > 0");
    }

    return sar::Result<BridgeConfig>::makeOk(std::move(cfg));
}

} // namespace

sar::Result<BridgeConfig> loadBridgeConfigFile(const std::string& path) {
    if (path.empty()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Config file path cannot be empty");
    }

    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Cannot open config file: " + path);
    }

    const Json j = Json::parse(ifs, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
        return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidJson,
                                                  "Config file must contain a valid JSON object");
    }

    BridgeConfig cfg{};

    if (j.contains("fc_uri")) {
        auto r = readJsonString(j, "fc_uri");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.fc_uri = std::move(*r.value);
    }
    if (j.contains("gcs_uri")) {
        auto r = readJsonString(j, "gcs_uri");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.gcs_uri = std::move(*r.value);
    }
    if (j.contains("vision_uri")) {
        auto r = readJsonString(j, "vision_uri");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.vision_uri = std::move(*r.value);
    }
    if (j.contains("extra_out_uris")) {
        const Json& arr = j["extra_out_uris"];
        if (!arr.is_array()) {
            return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "extra_out_uris must be an array of strings");
        }
        cfg.extra_out_uris.clear();
        for (const auto& elem : arr) {
            if (!elem.is_string()) {
                return sar::Result<BridgeConfig>::makeErr(
                    sar::ErrorCode::InvalidFieldValue,
                    "Every item in extra_out_uris must be a string");
            }
            cfg.extra_out_uris.push_back(elem.get<std::string>());
        }
    }
    if (j.contains("vision_read_only")) {
        auto r = readJsonBool(j, "vision_read_only");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.vision_read_only = *r.value;
    }
    if (j.contains("rpc_port")) {
        auto r = parseJsonUintRange(j, "rpc_port", 0, std::numeric_limits<std::uint16_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.rpc_port = static_cast<std::uint16_t>(*r.value);
    }
    if (j.contains("rpc_bind_host")) {
        auto r = readJsonString(j, "rpc_bind_host");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.rpc_bind_host = std::move(*r.value);
    }
    if (j.contains("companion_sysid")) {
        auto r = parseJsonUintRange(j, "companion_sysid", 1, std::numeric_limits<std::uint8_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.companion_sysid = static_cast<std::uint8_t>(*r.value);
    }
    if (j.contains("companion_compid")) {
        auto r = parseJsonUintRange(j, "companion_compid", 1, std::numeric_limits<std::uint8_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.companion_compid = static_cast<std::uint8_t>(*r.value);
    }
    if (j.contains("enable_companion_heartbeat")) {
        auto r = readJsonBool(j, "enable_companion_heartbeat");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.enable_companion_heartbeat = *r.value;
    }
    if (j.contains("vehicle_watchdog_ms")) {
        auto r = parseJsonUintRange(j, "vehicle_watchdog_ms", 1,
                                    std::numeric_limits<std::uint32_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.vehicle_watchdog_ms = static_cast<std::uint32_t>(*r.value);
    }
    if (j.contains("telemetry_max_staleness_ms")) {
        auto r = parseJsonInt64Range(j, "telemetry_max_staleness_ms", 1,
                                     std::numeric_limits<std::int64_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.telemetry_max_staleness_ms = *r.value;
    }
    if (j.contains("duration_ms")) {
        auto r = parseJsonUintRange(j, "duration_ms", 0, std::numeric_limits<std::uint32_t>::max());
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.duration_ms = static_cast<std::uint32_t>(*r.value);
    }
    if (j.contains("verbose")) {
        auto r = readJsonBool(j, "verbose");
        if (!r.ok()) {
            return sar::Result<BridgeConfig>::makeErr(r.error.code, r.error.message);
        }
        cfg.verbose = *r.value;
    }

    return validateBridgeConfig(std::move(cfg));
}

sar::Result<BridgeConfig> parseBridgeArgs(int argc, const char* const* argv) {
    BridgeConfig cfg{};
    if (argc <= 1 || argv == nullptr) {
        return validateBridgeConfig(std::move(cfg));
    }

    std::string config_path;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i] != nullptr ? argv[i] : "");
        if (arg == "-h" || arg == "--help") {
            cfg.show_help = true;
            return sar::Result<BridgeConfig>::makeOk(std::move(cfg));
        }
        if (arg == "--config") {
            if (i + 1 >= argc || argv[i + 1] == nullptr) {
                return sar::Result<BridgeConfig>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                          "Missing value for --config");
            }
            config_path = argv[++i];
        }
    }

    if (!config_path.empty()) {
        auto loaded = loadBridgeConfigFile(config_path);
        if (!loaded.ok()) {
            return loaded;
        }
        cfg = std::move(*loaded.value);
    }

    bool saw_extra_out_cli = false;
    auto requireNextValue = [&](int& idx, std::string_view flag) -> sar::Result<std::string_view> {
        if (idx + 1 >= argc || argv[idx + 1] == nullptr) {
            return sar::Result<std::string_view>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Missing value for flag: " + std::string(flag));
        }
        return sar::Result<std::string_view>::makeOk(std::string_view(argv[++idx]));
    };

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i] != nullptr ? argv[i] : "");
        if (arg == "--config") {
            ++i; // Already loaded in pre-scan
            continue;
        }
        if (arg == "--fc-uri") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            cfg.fc_uri = std::string(*val.value);
        } else if (arg == "--gcs") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            cfg.gcs_uri = std::string(*val.value);
        } else if (arg == "--vision") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            cfg.vision_uri = std::string(*val.value);
        } else if (arg == "--vision-writable") {
            cfg.vision_read_only = false;
        } else if (arg == "--extra-out") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            if (!saw_extra_out_cli) {
                cfg.extra_out_uris.clear();
                saw_extra_out_cli = true;
            }
            cfg.extra_out_uris.emplace_back(*val.value);
        } else if (arg == "--rpc-port") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            std::uint64_t parsed = 0;
            if (!parseCliUint64(*val.value, parsed) ||
                parsed > std::numeric_limits<std::uint16_t>::max()) {
                return sar::Result<BridgeConfig>::makeErr(
                    sar::ErrorCode::InvalidFieldValue,
                    "Invalid --rpc-port (must be 0..65535)");
            }
            cfg.rpc_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--rpc-host") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            cfg.rpc_bind_host = std::string(*val.value);
        } else if (arg == "--sysid") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            std::uint64_t parsed = 0;
            if (!parseCliUint64(*val.value, parsed) || parsed < 1 ||
                parsed > std::numeric_limits<std::uint8_t>::max()) {
                return sar::Result<BridgeConfig>::makeErr(
                    sar::ErrorCode::InvalidFieldValue,
                    "Invalid --sysid (must be 1..255)");
            }
            cfg.companion_sysid = static_cast<std::uint8_t>(parsed);
        } else if (arg == "--compid") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            std::uint64_t parsed = 0;
            if (!parseCliUint64(*val.value, parsed) || parsed < 1 ||
                parsed > std::numeric_limits<std::uint8_t>::max()) {
                return sar::Result<BridgeConfig>::makeErr(
                    sar::ErrorCode::InvalidFieldValue,
                    "Invalid --compid (must be 1..255)");
            }
            cfg.companion_compid = static_cast<std::uint8_t>(parsed);
        } else if (arg == "--no-companion-hb") {
            cfg.enable_companion_heartbeat = false;
        } else if (arg == "--duration-ms") {
            auto val = requireNextValue(i, arg);
            if (!val.ok()) {
                return sar::Result<BridgeConfig>::makeErr(val.error.code, val.error.message);
            }
            std::uint64_t parsed = 0;
            if (!parseCliUint64(*val.value, parsed) ||
                parsed > std::numeric_limits<std::uint32_t>::max()) {
                return sar::Result<BridgeConfig>::makeErr(
                    sar::ErrorCode::InvalidFieldValue,
                    "Invalid --duration-ms");
            }
            cfg.duration_ms = static_cast<std::uint32_t>(parsed);
        } else if (arg == "--verbose") {
            cfg.verbose = true;
        } else {
            return sar::Result<BridgeConfig>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Unknown argument: " + std::string(arg));
        }
    }

    return validateBridgeConfig(std::move(cfg));
}

} // namespace sar::bridge
