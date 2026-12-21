#include <array>
#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "sar_bridge/link_uri.hpp"
#include "sar_bridge/mavlink_router.hpp"
#include "sar_bridge/rpc_server.hpp"
#include "sar_bridge/telemetry_buffer.hpp"
#include "sar_bridge/udp_link.hpp"

namespace {

using sar::bridge::RouterStats;
using sar::bridge::RpcServer;
using sar::bridge::TelemetryBuffer;
using sar::bridge::UdpLink;

[[nodiscard]] UdpLink makeUdpClientToPort(std::uint16_t port) {
    const auto uri = sar::bridge::parseLinkUri("udp://127.0.0.1:" + std::to_string(port));
    EXPECT_TRUE(uri.ok()) << uri.error.message;
    return UdpLink(*uri.value);
}

[[nodiscard]] std::string roundTripRpc(RpcServer& server,
                                       UdpLink& client,
                                       const TelemetryBuffer& telemetry,
                                       const RouterStats& stats,
                                       const std::string& fc_uri,
                                       std::int64_t now_mono_ms,
                                       const std::string& payload) {
    std::string err;
    const std::span<const std::uint8_t> tx_span(
        reinterpret_cast<const std::uint8_t*>(payload.data()),
        payload.size());
    EXPECT_TRUE(client.writeAll(tx_span, err)) << err;

    std::array<std::uint8_t, 8192> rx_buf{};
    for (int attempt = 0; attempt < 100; ++attempt) {
        (void)server.pollAndServe(telemetry, stats, fc_uri, now_mono_ms);
        const std::ptrdiff_t n = client.readSome(rx_buf, err);
        EXPECT_GE(n, 0) << err;
        if (n > 0) {
            return std::string(reinterpret_cast<const char*>(rx_buf.data()),
                               static_cast<std::size_t>(n));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ADD_FAILURE() << "Timed out waiting for RPC UDP response";
    return {};
}

TEST(RpcServerTest, ServesInterpolatedPoseAtAndHealthJson) {
    RpcServer server("127.0.0.1", 0);
    std::string err;
    ASSERT_TRUE(server.start(err)) << err;
    EXPECT_TRUE(server.isRunning());
    const std::uint16_t port = server.boundPort();
    ASSERT_GT(port, 0U);

    TelemetryBuffer telemetry;
    telemetry.recordGlobalPosition(1000, 1000, 40.9050, 29.2770, 30.0);
    telemetry.recordAttitude(1000, 1000, -4.0, 2.0, 355.0);
    telemetry.recordGlobalPosition(1100, 1100, 40.9060, 29.2780, 34.0);
    telemetry.recordAttitude(1100, 1100, 4.0, 6.0, 5.0);

    RouterStats stats{};
    stats.fc_connected = true;
    stats.mavlink_ok = true;
    stats.vehicle_sysid = 1;
    stats.vehicle_compid = 1;
    stats.last_vehicle_hb_age_ms = 120;
    stats.rx_packets = 1420;
    stats.tx_packets = 38;
    stats.dropped_packets = 2;
    stats.rejected_vision_packets = 3;
    stats.packet_loss_pct = 0.14;
    stats.rx_hz = 24.5;
    stats.pose_buffer_size = telemetry.size();
    stats.uptime_ms = 62500;

    UdpLink client = makeUdpClientToPort(port);
    ASSERT_TRUE(client.open());

    {
        const std::string reply_raw = roundTripRpc(
            server,
            client,
            telemetry,
            stats,
            "serial:///dev/ttyAMA0:921600",
            1120,
            R"({"cmd":"pose_at","req_id":7,"ts_mono_ms":1050})");
        ASSERT_FALSE(reply_raw.empty());

        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_TRUE(json.value("ok", false));
        EXPECT_EQ(json.value("req_id", 0), 7);
        EXPECT_EQ(json.value("ts_mono_ms", std::int64_t{0}), 1050);
        EXPECT_TRUE(json.value("interpolated", false));
        EXPECT_EQ(json.value("nearest_sample_age_ms", std::int64_t{-1}), 50);
        EXPECT_EQ(json.value("bracket_span_ms", std::int64_t{-1}), 100);

        ASSERT_TRUE(json.contains("pose") && json["pose"].is_object());
        const auto& pose = json["pose"];
        EXPECT_NEAR(pose.at("lat_deg").get<double>(), 40.9055, 1e-9);
        EXPECT_NEAR(pose.at("lon_deg").get<double>(), 29.2775, 1e-9);
        EXPECT_NEAR(pose.at("rel_alt_m").get<double>(), 32.0, 1e-9);
        EXPECT_NEAR(pose.at("roll_deg").get<double>(), 0.0, 1e-9);
        EXPECT_NEAR(pose.at("pitch_deg").get<double>(), 4.0, 1e-9);
        EXPECT_NEAR(pose.at("yaw_deg").get<double>(), 0.0, 1e-6);
    }

    {
        // Omitting ts_mono_ms uses now_mono_ms (1120 -> clamped to 1100 sample, age 20 ms)
        const std::string reply_raw = roundTripRpc(
            server,
            client,
            telemetry,
            stats,
            "serial:///dev/ttyAMA0:921600",
            1120,
            R"({"cmd":"pose_at","req_id":"latest"})");
        ASSERT_FALSE(reply_raw.empty());

        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_TRUE(json.value("ok", false));
        EXPECT_EQ(json.value("req_id", std::string{}), "latest");
        EXPECT_EQ(json.value("ts_mono_ms", std::int64_t{0}), 1120);
        EXPECT_FALSE(json.value("interpolated", true));
        EXPECT_EQ(json.value("nearest_sample_age_ms", std::int64_t{-1}), 20);
        EXPECT_NEAR(json.at("pose").at("yaw_deg").get<double>(), 5.0, 1e-6);
    }

    {
        const std::string reply_raw = roundTripRpc(
            server,
            client,
            telemetry,
            stats,
            "serial:///dev/ttyAMA0:921600",
            1120,
            R"({"cmd":"health","req_id":8})");
        ASSERT_FALSE(reply_raw.empty());

        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_TRUE(json.value("ok", false));
        EXPECT_EQ(json.value("req_id", 0), 8);
        EXPECT_EQ(json.value("fc_uri", std::string{}), "serial:///dev/ttyAMA0:921600");
        EXPECT_TRUE(json.value("fc_connected", false));
        EXPECT_TRUE(json.value("mavlink_ok", false));
        EXPECT_EQ(json.value("vehicle_sysid", 0), 1);
        EXPECT_EQ(json.value("vehicle_compid", 0), 1);
        EXPECT_EQ(json.value("last_vehicle_hb_age_ms", std::int64_t{-1}), 120);
        EXPECT_EQ(json.value("rx_packets", std::uint64_t{0}), 1420U);
        EXPECT_EQ(json.value("tx_packets", std::uint64_t{0}), 38U);
        EXPECT_EQ(json.value("dropped_packets", std::uint64_t{0}), 2U);
        EXPECT_EQ(json.value("rejected_vision_packets", std::uint64_t{0}), 3U);
        EXPECT_NEAR(json.value("packet_loss_pct", 0.0), 0.14, 1e-9);
        EXPECT_NEAR(json.value("rx_hz", 0.0), 24.5, 1e-9);
        EXPECT_EQ(json.value("pose_buffer_size", std::size_t{0}), 2U);
        EXPECT_EQ(json.value("uptime_ms", std::int64_t{0}), 62500);
    }

    server.stop();
    EXPECT_FALSE(server.isRunning());
    EXPECT_EQ(server.boundPort(), 0U);
}

TEST(RpcServerTest, RejectsStalePoseInvalidJsonAndUnknownCommandsSafely) {
    RpcServer server("127.0.0.1", 0);
    std::string err;
    ASSERT_TRUE(server.start(err)) << err;
    const std::uint16_t port = server.boundPort();
    ASSERT_GT(port, 0U);

    TelemetryBuffer telemetry;
    telemetry.recordGlobalPosition(1000, 1000, 40.9050, 29.2770, 30.0);
    telemetry.recordAttitude(1000, 1000, 0.0, 0.0, 90.0);

    RouterStats stats{};
    stats.pose_buffer_size = telemetry.size();

    UdpLink client = makeUdpClientToPort(port);
    ASSERT_TRUE(client.open());

    // 1. Stale pose_at (> 500 ms)
    {
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 3000,
            R"({"cmd":"pose_at","req_id":11,"ts_mono_ms":2000})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_EQ(json.value("req_id", 0), 11);
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 2. Non-integer ts_mono_ms
    {
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1100,
            R"({"cmd":"pose_at","req_id":12,"ts_mono_ms":"not_an_int"})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_EQ(json.value("req_id", 0), 12);
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 3. Invalid / truncated JSON
    {
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1100,
            "{bad");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 4. Missing cmd
    {
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1100,
            R"({"req_id":13})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_EQ(json.value("req_id", 0), 13);
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 5. Unknown cmd
    {
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1100,
            R"({"cmd":"unknown_op","req_id":14})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_EQ(json.value("req_id", 0), 14);
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 6. Oversized payload (> kMaxRequestBytes)
    {
        const std::string oversized(RpcServer::kMaxRequestBytes + 128U, 'x');
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1100, oversized);
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_FALSE(json.value("ok", true));
        EXPECT_FALSE(json.value("error", std::string{}).empty());
    }

    // 7. Closed client before reply (triggers ICMP Port Unreachable / WSAECONNRESET on Windows)
    {
        UdpLink transient = makeUdpClientToPort(port);
        ASSERT_TRUE(transient.open());
        const std::string req = R"({"cmd":"health","req_id":99})";
        const std::span<const std::uint8_t> req_bytes(
            reinterpret_cast<const std::uint8_t*>(req.data()), req.size());
        ASSERT_TRUE(transient.writeAll(req_bytes, err)) << err;
        transient.close();

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        (void)server.pollAndServe(telemetry, stats, "udp://127.0.0.1:14550", 1100);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        (void)server.pollAndServe(telemetry, stats, "udp://127.0.0.1:14550", 1105);
        EXPECT_TRUE(server.isRunning());

        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, "udp://127.0.0.1:14550", 1110,
            R"({"cmd":"health","req_id":100})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_TRUE(json.value("ok", false));
        EXPECT_EQ(json.value("req_id", 0), 100);
    }

    // 8. Non-UTF-8 fc_uri bytes serialize safely using replace handler instead of terminating
    {
        const std::string bad_utf8_fc_uri = "serial://\xFF\xFE/dev/ttyAMA0:921600";
        const std::string reply_raw = roundTripRpc(
            server, client, telemetry, stats, bad_utf8_fc_uri, 1115,
            R"({"cmd":"health","req_id":101})");
        const auto json = nlohmann::json::parse(reply_raw, nullptr, false);
        ASSERT_FALSE(json.is_discarded()) << reply_raw;
        EXPECT_TRUE(json.value("ok", false));
        EXPECT_EQ(json.value("req_id", 0), 101);
        EXPECT_FALSE(json.value("fc_uri", std::string{}).empty());
    }

    EXPECT_TRUE(server.isRunning());
    server.stop();
}

} // namespace
