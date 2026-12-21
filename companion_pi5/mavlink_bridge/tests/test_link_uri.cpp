#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "sar_bridge/bridge_config.hpp"
#include "sar_bridge/link.hpp"
#include "sar_bridge/link_uri.hpp"
#include "sar_bridge/mavlink_headers.hpp"

namespace {

class TempFileGuard {
public:
    explicit TempFileGuard(std::filesystem::path path) : path_(std::move(path)) {}
    ~TempFileGuard() {
        std::error_code ec;
        std::filesystem::remove(path_, ec);
    }

    TempFileGuard(const TempFileGuard&) = delete;
    TempFileGuard& operator=(const TempFileGuard&) = delete;

    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::filesystem::path path_;
};

TEST(LinkUriTest, ParsesSerialPosixWindowsAndAutoUris) {
    {
        const auto res = sar::bridge::parseLinkUri("serial:///dev/ttyAMA0:921600");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Serial);
        EXPECT_EQ(res.value->serial_device, "/dev/ttyAMA0");
        EXPECT_EQ(res.value->baud_rate, 921600U);
        EXPECT_FALSE(res.value->serial_auto);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "serial:///dev/ttyAMA0:921600");
    }

    {
        const auto res = sar::bridge::parseLinkUri("serial:///dev/ttyAMA0");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->serial_device, "/dev/ttyAMA0");
        EXPECT_EQ(res.value->baud_rate, 921600U);
    }

    {
        const auto res = sar::bridge::parseLinkUri("serial:///dev/ttyACM0");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Serial);
        EXPECT_EQ(res.value->serial_device, "/dev/ttyACM0");
        EXPECT_EQ(res.value->baud_rate, 115200U);
        EXPECT_FALSE(res.value->serial_auto);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "serial:///dev/ttyACM0:115200");
    }

    {
        const auto res = sar::bridge::parseLinkUri("  serial://COM4:115200\t");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Serial);
        EXPECT_EQ(res.value->serial_device, "COM4");
        EXPECT_EQ(res.value->baud_rate, 115200U);
        EXPECT_FALSE(res.value->serial_auto);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "serial://COM4:115200");
    }

    {
        const auto res = sar::bridge::parseLinkUri("serial://auto");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Serial);
        EXPECT_EQ(res.value->serial_device, "auto");
        EXPECT_EQ(res.value->baud_rate, 115200U);
        EXPECT_TRUE(res.value->serial_auto);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "serial://auto:115200");
    }

    {
        const auto res = sar::bridge::parseLinkUri("serial://auto:500000");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Serial);
        EXPECT_EQ(res.value->serial_device, "auto");
        EXPECT_EQ(res.value->baud_rate, 500000U);
        EXPECT_TRUE(res.value->serial_auto);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "serial://auto:500000");
    }
}

TEST(LinkUriTest, ParsesUdpUdpListenTcpAndTcpServerUris) {
    {
        const auto res = sar::bridge::parseLinkUri("udp://192.168.1.50:14550");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Udp);
        EXPECT_EQ(res.value->host, "192.168.1.50");
        EXPECT_EQ(res.value->port, 14550U);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "udp://192.168.1.50:14550");
    }

    {
        const auto res = sar::bridge::parseLinkUri("udp-listen://0.0.0.0:14551?peer=192.168.1.10:14550");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::UdpListen);
        EXPECT_EQ(res.value->host, "0.0.0.0");
        EXPECT_EQ(res.value->port, 14551U);
        EXPECT_EQ(res.value->peer_host, "192.168.1.10");
        EXPECT_EQ(res.value->peer_port, 14550U);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value),
                  "udp-listen://0.0.0.0:14551?peer=192.168.1.10:14550");
    }

    {
        const auto res = sar::bridge::parseLinkUri("udp-listen://0.0.0.0:14551");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::UdpListen);
        EXPECT_EQ(res.value->host, "0.0.0.0");
        EXPECT_EQ(res.value->port, 14551U);
        EXPECT_TRUE(res.value->peer_host.empty());
        EXPECT_EQ(res.value->peer_port, 0U);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "udp-listen://0.0.0.0:14551");
    }

    {
        const auto res = sar::bridge::parseLinkUri("tcp://127.0.0.1:5760");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::Tcp);
        EXPECT_EQ(res.value->host, "127.0.0.1");
        EXPECT_EQ(res.value->port, 5760U);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "tcp://127.0.0.1:5760");
    }

    {
        const auto res = sar::bridge::parseLinkUri("tcp-server://0.0.0.0:5762");
        ASSERT_TRUE(res.ok()) << res.error.message;
        EXPECT_EQ(res.value->scheme, sar::bridge::LinkScheme::TcpServer);
        EXPECT_EQ(res.value->host, "0.0.0.0");
        EXPECT_EQ(res.value->port, 5762U);
        EXPECT_EQ(sar::bridge::formatLinkUri(*res.value), "tcp-server://0.0.0.0:5762");
    }
}

TEST(LinkUriTest, RejectsMalformedUrisAndInvalidPortsOrBauds) {
    const std::vector<std::string> invalid_uris = {
        "",
        "   ",
        "udp_127.0.0.1:14550",
        "http://x:80",
        "serial://",
        "serial:///",
        "serial://:115200",
        "serial:///dev/ttyAMA0:0",
        "serial:///dev/ttyAMA0:1199",
        "serial:///dev/ttyAMA0:4000001",
        "serial:///dev/ttyAMA0:abc",
        "serial://COM4:",
        "udp://",
        "udp://:14550",
        "udp://127.0.0.1",
        "udp://127.0.0.1:0",
        "udp://127.0.0.1:99999",
        "udp://127.0.0.1:14550?peer=1.2.3.4:5",
        "tcp://127.0.0.1:notaport",
        "tcp-server://:5762",
        "udp-listen://0.0.0.0:14550?",
        "udp-listen://0.0.0.0:14550?bad=1",
        "udp-listen://0.0.0.0:14550?peer=192.168.1.10:0",
        "udp-listen://0.0.0.0:14550?peer=:14550",
    };

    for (const auto& uri : invalid_uris) {
        const auto res = sar::bridge::parseLinkUri(uri);
        EXPECT_FALSE(res.ok()) << "Expected failure for URI: '" << uri << "'";
        EXPECT_NE(res.error.code, sar::ErrorCode::Ok);
        EXPECT_FALSE(res.error.message.empty());
    }
}

TEST(BridgeConfigTest, LoadsBridgeConfigFromJsonAndAppliesCliOverrides) {
    EXPECT_GE(MAVLINK_VERSION, 2);
    EXPECT_EQ(static_cast<int>(sar::bridge::LinkState::Disconnected), 0);

    const auto tmp_dir = std::filesystem::temp_directory_path();
    const auto valid_cfg_path = tmp_dir / "sar_bridge_test_valid_config.json";
    const auto bad_json_path = tmp_dir / "sar_bridge_test_bad_config.json";
    TempFileGuard guard_valid(valid_cfg_path);
    TempFileGuard guard_bad(bad_json_path);

    {
        std::ofstream ofs(valid_cfg_path, std::ios::trunc);
        ASSERT_TRUE(ofs.is_open());
        ofs << R"({
  "fc_uri": "serial:///dev/ttyAMA0:921600",
  "gcs_uri": "udp://192.168.1.50:14550",
  "vision_uri": "udp://127.0.0.1:14540",
  "extra_out_uris": ["udp://10.0.0.2:14551"],
  "vision_read_only": true,
  "rpc_port": 14542,
  "rpc_bind_host": "127.0.0.1",
  "companion_sysid": 42,
  "companion_compid": 191,
  "enable_companion_heartbeat": true,
  "vehicle_watchdog_ms": 3500,
  "telemetry_max_staleness_ms": 600,
  "duration_ms": 0,
  "verbose": false
})";
    }

    {
        const auto loaded = sar::bridge::loadBridgeConfigFile(valid_cfg_path.string());
        ASSERT_TRUE(loaded.ok()) << loaded.error.message;
        EXPECT_EQ(loaded.value->fc_uri, "serial:///dev/ttyAMA0:921600");
        EXPECT_EQ(loaded.value->gcs_uri, "udp://192.168.1.50:14550");
        EXPECT_EQ(loaded.value->vision_uri, "udp://127.0.0.1:14540");
        ASSERT_EQ(loaded.value->extra_out_uris.size(), 1U);
        EXPECT_EQ(loaded.value->extra_out_uris[0], "udp://10.0.0.2:14551");
        EXPECT_TRUE(loaded.value->vision_read_only);
        EXPECT_EQ(loaded.value->rpc_port, 14542U);
        EXPECT_EQ(loaded.value->companion_sysid, 42U);
        EXPECT_EQ(loaded.value->companion_compid, 191U);
        EXPECT_TRUE(loaded.value->enable_companion_heartbeat);
        EXPECT_EQ(loaded.value->vehicle_watchdog_ms, 3500U);
        EXPECT_EQ(loaded.value->telemetry_max_staleness_ms, 600);
    }

    {
        const std::string cfg_str = valid_cfg_path.string();
        const char* argv[] = {
            "sar_mav_bridge",
            "--config", cfg_str.c_str(),
            "--fc-uri", "tcp://127.0.0.1:5760",
            "--vision-writable",
            "--no-companion-hb",
            "--rpc-port", "0",
            "--extra-out", "udp://127.0.0.1:14552",
            "--extra-out", "tcp-server://0.0.0.0:5762",
            "--verbose"
        };
        const int argc = static_cast<int>(sizeof(argv) / sizeof(argv[0]));
        const auto cli = sar::bridge::parseBridgeArgs(argc, argv);
        ASSERT_TRUE(cli.ok()) << cli.error.message;
        EXPECT_EQ(cli.value->fc_uri, "tcp://127.0.0.1:5760");
        EXPECT_EQ(cli.value->gcs_uri, "udp://192.168.1.50:14550");
        EXPECT_FALSE(cli.value->vision_read_only);
        EXPECT_FALSE(cli.value->enable_companion_heartbeat);
        EXPECT_EQ(cli.value->rpc_port, 0U);
        EXPECT_TRUE(cli.value->verbose);
        ASSERT_EQ(cli.value->extra_out_uris.size(), 2U);
        EXPECT_EQ(cli.value->extra_out_uris[0], "udp://127.0.0.1:14552");
        EXPECT_EQ(cli.value->extra_out_uris[1], "tcp-server://0.0.0.0:5762");
    }

    {
        std::ofstream ofs(bad_json_path, std::ios::trunc);
        ASSERT_TRUE(ofs.is_open());
        ofs << "{ this is not valid json";
    }
    {
        const auto bad = sar::bridge::loadBridgeConfigFile(bad_json_path.string());
        EXPECT_FALSE(bad.ok());
        EXPECT_EQ(bad.error.code, sar::ErrorCode::InvalidJson);
    }

    {
        const char* argv[] = {"sar_mav_bridge", "--rpc-port", "70000"};
        const auto bad_port = sar::bridge::parseBridgeArgs(3, argv);
        EXPECT_FALSE(bad_port.ok());
        EXPECT_EQ(bad_port.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    {
        const char* argv[] = {"sar_mav_bridge", "--sysid", "0"};
        const auto bad_sysid = sar::bridge::parseBridgeArgs(3, argv);
        EXPECT_FALSE(bad_sysid.ok());
    }

    {
        const char* argv[] = {"sar_mav_bridge", "--unknown-flag"};
        const auto bad_flag = sar::bridge::parseBridgeArgs(2, argv);
        EXPECT_FALSE(bad_flag.ok());
    }

    {
        const char* argv[] = {"sar_mav_bridge", "--fc-uri"};
        const auto missing_val = sar::bridge::parseBridgeArgs(2, argv);
        EXPECT_FALSE(missing_val.ok());
    }

    {
        std::ofstream ofs(bad_json_path, std::ios::trunc);
        ASSERT_TRUE(ofs.is_open());
        ofs << R"({"rpc_port": 70000})";
    }
    {
        const auto bad = sar::bridge::loadBridgeConfigFile(bad_json_path.string());
        EXPECT_FALSE(bad.ok());
        EXPECT_EQ(bad.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    {
        std::ofstream ofs(bad_json_path, std::ios::trunc);
        ASSERT_TRUE(ofs.is_open());
        ofs << R"({"companion_sysid": 0})";
    }
    {
        const auto bad = sar::bridge::loadBridgeConfigFile(bad_json_path.string());
        EXPECT_FALSE(bad.ok());
    }

    {
        std::ofstream ofs(bad_json_path, std::ios::trunc);
        ASSERT_TRUE(ofs.is_open());
        ofs << R"({"vision_uri": ""})";
    }
    {
        const auto ok_empty_vision = sar::bridge::loadBridgeConfigFile(bad_json_path.string());
        ASSERT_TRUE(ok_empty_vision.ok()) << ok_empty_vision.error.message;
        EXPECT_TRUE(ok_empty_vision.value->vision_uri.empty());
    }

    {
        const char* argv[] = {"sar_mav_bridge", "--help"};
        const auto help = sar::bridge::parseBridgeArgs(2, argv);
        ASSERT_TRUE(help.ok()) << help.error.message;
        EXPECT_TRUE(help.value->show_help);
    }
}

} // namespace
