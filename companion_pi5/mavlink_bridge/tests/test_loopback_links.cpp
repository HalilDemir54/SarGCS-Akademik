#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "sar_bridge/bridge_config.hpp"
#include "sar_bridge/link_uri.hpp"
#include "sar_bridge/mavlink_headers.hpp"
#include "sar_bridge/mavlink_router.hpp"
#include "sar_bridge/serial_link.hpp"
#include "sar_bridge/tcp_link.hpp"
#include "sar_bridge/udp_link.hpp"

namespace {

using sar::bridge::BridgeConfig;
using sar::bridge::IByteLink;
using sar::bridge::LinkEndpoint;
using sar::bridge::LinkState;
using sar::bridge::MavlinkRouter;
using sar::bridge::SerialLink;
using sar::bridge::TcpLink;
using sar::bridge::UdpLink;

[[nodiscard]] LinkEndpoint mustParseUri(const std::string& uri) {
    const auto res = sar::bridge::parseLinkUri(uri);
    EXPECT_TRUE(res.ok()) << uri << " -> " << res.error.message;
    return res.value.value_or(LinkEndpoint{});
}

[[nodiscard]] LinkEndpoint makeUdpListenEndpoint(std::string host, std::uint16_t port) {
    LinkEndpoint ep{};
    ep.scheme = sar::bridge::LinkScheme::UdpListen;
    ep.host = std::move(host);
    ep.port = port;
    return ep;
}

[[nodiscard]] LinkEndpoint makeTcpServerEndpoint(std::string host, std::uint16_t port) {
    LinkEndpoint ep{};
    ep.scheme = sar::bridge::LinkScheme::TcpServer;
    ep.host = std::move(host);
    ep.port = port;
    return ep;
}

[[nodiscard]] std::vector<std::uint8_t> serializeMsg(const mavlink_message_t& msg) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buf{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &msg);
    return std::vector<std::uint8_t>(buf.begin(), buf.begin() + len);
}

[[nodiscard]] mavlink_message_t makeVehicleHeartbeat(mavlink_status_t& status) {
    mavlink_heartbeat_t hb{};
    hb.type = MAV_TYPE_QUADROTOR;
    hb.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
    hb.base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    hb.custom_mode = 5;
    hb.system_status = MAV_STATE_ACTIVE;
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_encode_status(1, 1, &status, &msg, &hb);
    return msg;
}

[[nodiscard]] mavlink_message_t makeAttitudeMsg(mavlink_status_t& status,
                                                std::uint32_t time_boot_ms,
                                                float roll_rad,
                                                float pitch_rad,
                                                float yaw_rad) {
    mavlink_attitude_t att{};
    att.time_boot_ms = time_boot_ms;
    att.roll = roll_rad;
    att.pitch = pitch_rad;
    att.yaw = yaw_rad;
    mavlink_message_t msg{};
    mavlink_msg_attitude_encode_status(1, 1, &status, &msg, &att);
    return msg;
}

[[nodiscard]] mavlink_message_t makeGlobalPosMsg(mavlink_status_t& status,
                                                 std::uint32_t time_boot_ms,
                                                 std::int32_t lat_e7,
                                                 std::int32_t lon_e7,
                                                 std::int32_t rel_alt_mm) {
    mavlink_global_position_int_t gpos{};
    gpos.time_boot_ms = time_boot_ms;
    gpos.lat = lat_e7;
    gpos.lon = lon_e7;
    gpos.alt = rel_alt_mm + 50000;
    gpos.relative_alt = rel_alt_mm;
    gpos.hdg = 0;
    mavlink_message_t msg{};
    mavlink_msg_global_position_int_encode_status(1, 1, &status, &msg, &gpos);
    return msg;
}

[[nodiscard]] mavlink_message_t makeGcsCommandLong(mavlink_status_t& status,
                                                   std::uint16_t cmd) {
    mavlink_command_long_t cmd_long{};
    cmd_long.target_system = 1;
    cmd_long.target_component = 1;
    cmd_long.command = cmd;
    cmd_long.confirmation = 0;
    cmd_long.param1 = 1.0F;
    mavlink_message_t msg{};
    mavlink_msg_command_long_encode_status(255, 190, &status, &msg, &cmd_long);
    return msg;
}

void drainMavlinkFromLink(IByteLink& link,
                          mavlink_message_t& rx_buf,
                          mavlink_status_t& rx_status,
                          std::vector<mavlink_message_t>& out_msgs) {
    std::array<std::uint8_t, 4096> buf{};
    std::string err;
    for (int i = 0; i < 16; ++i) {
        const std::ptrdiff_t n = link.readSome(buf, err);
        EXPECT_GE(n, 0) << err;
        if (n <= 0) {
            break;
        }
        for (std::ptrdiff_t idx = 0; idx < n; ++idx) {
            mavlink_message_t decoded{};
            mavlink_status_t out_status{};
            const std::uint8_t res = mavlink_parse_char_buffer(
                &rx_buf,
                &rx_status,
                buf[static_cast<std::size_t>(idx)],
                &decoded,
                &out_status);
            if (res == static_cast<std::uint8_t>(MAVLINK_FRAMING_OK)) {
                out_msgs.push_back(decoded);
            }
        }
    }
}

[[nodiscard]] std::uint16_t allocateUnusedUdpPort() {
    UdpLink probe(makeUdpListenEndpoint("127.0.0.1", 0));
    EXPECT_TRUE(probe.open());
    const std::uint16_t port = probe.boundPort();
    EXPECT_GT(port, 0U);
    probe.close();
    return port;
}

[[nodiscard]] std::uint16_t allocateUnusedTcpPort() {
    TcpLink probe(makeTcpServerEndpoint("127.0.0.1", 0));
    EXPECT_TRUE(probe.open());
    const std::uint16_t port = probe.boundPort();
    EXPECT_GT(port, 0U);
    probe.close();
    return port;
}

TEST(LoopbackLinksTest, UdpListenLearnsPeerAndToleratesOfflineTargetsWSAECONNRESET) {
    const std::uint16_t offline_port = allocateUnusedUdpPort();

    // Verify standalone UdpLink resilience against ICMP Port Unreachable / WSAECONNRESET
    {
        UdpLink offline_target(mustParseUri("udp://127.0.0.1:" + std::to_string(offline_port)));
        ASSERT_TRUE(offline_target.open());
        EXPECT_TRUE(offline_target.hasPeer());
        EXPECT_GT(offline_target.boundPort(), 0U);

        std::string err;
        const std::array<std::uint8_t, 4> ping{0x01, 0x02, 0x03, 0x04};
        std::array<std::uint8_t, 256> sink{};
        for (int i = 0; i < 5; ++i) {
            EXPECT_TRUE(offline_target.writeAll(ping, err)) << err;
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
            const std::ptrdiff_t n = offline_target.readSome(sink, err);
            EXPECT_EQ(n, 0) << err;
            EXPECT_TRUE(offline_target.isOpen());
            EXPECT_EQ(offline_target.state(), LinkState::Connected);
        }
    }

    // Bind real localhost GCS listener (auto-learns peer) & FC listener
    auto gcs_listener = std::make_unique<UdpLink>(makeUdpListenEndpoint("127.0.0.1", 0));
    ASSERT_TRUE(gcs_listener->open());
    const std::uint16_t gcs_port = gcs_listener->boundPort();
    ASSERT_GT(gcs_port, 0U);
    EXPECT_FALSE(gcs_listener->hasPeer());

    // No-op writeAll while UdpListen has no peer yet must return true cleanly
    {
        std::string err;
        const std::array<std::uint8_t, 3> dummy{1, 2, 3};
        EXPECT_TRUE(gcs_listener->writeAll(dummy, err)) << err;
    }

    auto fc_listener = std::make_unique<UdpLink>(makeUdpListenEndpoint("127.0.0.1", 0));
    ASSERT_TRUE(fc_listener->open());
    const std::uint16_t fc_port = fc_listener->boundPort();
    ASSERT_GT(fc_port, 0U);

    UdpLink fc_sim(mustParseUri("udp://127.0.0.1:" + std::to_string(fc_port)));
    ASSERT_TRUE(fc_sim.open());

    BridgeConfig cfg;
    cfg.enable_companion_heartbeat = false;
    std::vector<std::unique_ptr<IByteLink>> extras;
    extras.push_back(std::make_unique<UdpLink>(
        mustParseUri("udp://127.0.0.1:" + std::to_string(offline_port))));

    MavlinkRouter router(
        cfg,
        std::move(fc_listener),
        std::make_unique<UdpLink>(mustParseUri("udp://127.0.0.1:" + std::to_string(gcs_port))),
        nullptr,
        std::move(extras));

    mavlink_status_t fc_tx_status{};
    std::string err;
    ASSERT_TRUE(fc_sim.writeAll(serializeMsg(makeVehicleHeartbeat(fc_tx_status)), err)) << err;
    ASSERT_TRUE(fc_sim.writeAll(
        serializeMsg(makeGlobalPosMsg(fc_tx_status, 100, 409051250, 292777440, 32400)), err))
        << err;
    ASSERT_TRUE(fc_sim.writeAll(
        serializeMsg(makeAttitudeMsg(fc_tx_status, 105, 0.0F, 0.0F, 1.5707963F)), err))
        << err;

    mavlink_message_t gcs_rx_buf{};
    mavlink_status_t gcs_rx_status{};
    std::vector<mavlink_message_t> gcs_received;
    std::int64_t now_ms = 1000;

    for (int i = 0; i < 60 && gcs_received.size() < 3U; ++i) {
        router.step(now_ms);
        drainMavlinkFromLink(*gcs_listener, gcs_rx_buf, gcs_rx_status, gcs_received);
        now_ms += 10;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    ASSERT_EQ(gcs_received.size(), 3U);
    EXPECT_EQ(gcs_received[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(gcs_received[1].msgid, MAVLINK_MSG_ID_GLOBAL_POSITION_INT);
    EXPECT_EQ(gcs_received[2].msgid, MAVLINK_MSG_ID_ATTITUDE);
    EXPECT_TRUE(gcs_listener->hasPeer());

    const auto stats = router.stats(now_ms);
    EXPECT_TRUE(stats.fc_connected);
    EXPECT_TRUE(stats.mavlink_ok);
    EXPECT_EQ(stats.rx_packets, 3U);

    const auto pose = router.telemetryBuffer().queryPoseAt(now_ms);
    ASSERT_TRUE(pose.ok()) << pose.error.message;
    EXPECT_NEAR(pose.value->pose.lat_deg, 40.905125, 1e-6);
    EXPECT_NEAR(pose.value->pose.yaw_deg, 90.0, 0.1);

    // Reverse direction: GCS listener replies to learned peer -> router -> FC sim
    mavlink_status_t gcs_tx_status{};
    ASSERT_TRUE(
        gcs_listener->writeAll(serializeMsg(makeGcsCommandLong(gcs_tx_status, 400)), err))
        << err;

    mavlink_message_t fc_rx_buf{};
    mavlink_status_t fc_rx_status{};
    std::vector<mavlink_message_t> fc_received;
    for (int i = 0; i < 60 && fc_received.empty(); ++i) {
        router.step(now_ms);
        drainMavlinkFromLink(fc_sim, fc_rx_buf, fc_rx_status, fc_received);
        now_ms += 10;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    ASSERT_EQ(fc_received.size(), 1U);
    EXPECT_EQ(fc_received[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);
    EXPECT_EQ(router.stats(now_ms).tx_packets, 1U);
}

TEST(LoopbackLinksTest, TcpClientAndServerExchangeDataNonBlockingly) {
    TcpLink server(makeTcpServerEndpoint("127.0.0.1", 0));
    ASSERT_TRUE(server.open());
    EXPECT_TRUE(server.isOpen());
    EXPECT_FALSE(server.hasClient());
    const std::uint16_t port = server.boundPort();
    ASSERT_GT(port, 0U);

    // Server writeAll when no client is connected must return true cleanly
    std::string err;
    const std::array<std::uint8_t, 4> idle_bytes{1, 2, 3, 4};
    EXPECT_TRUE(server.writeAll(idle_bytes, err)) << err;

    auto client = std::make_unique<TcpLink>(mustParseUri("tcp://127.0.0.1:" + std::to_string(port)));
    ASSERT_TRUE(client->open());
    EXPECT_TRUE(client->isOpen());

    // Drive non-blocking handshake & verify bidirectional MAVLink packet routing
    std::array<std::uint8_t, 512> scratch{};
    for (int i = 0; i < 60; ++i) {
        EXPECT_GE(server.readSome(scratch, err), 0) << err;
        EXPECT_GE(client->readSome(scratch, err), 0) << err;
        if (server.hasClient() && client->state() == LinkState::Connected) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(server.hasClient());
    ASSERT_EQ(client->state(), LinkState::Connected);

    // Route through MavlinkRouter using TcpLink as FC upstream and UdpListen as GCS
    auto gcs_listener = std::make_unique<UdpLink>(makeUdpListenEndpoint("127.0.0.1", 0));
    ASSERT_TRUE(gcs_listener->open());
    const std::uint16_t gcs_port = gcs_listener->boundPort();

    BridgeConfig cfg;
    cfg.enable_companion_heartbeat = false;
    MavlinkRouter router(
        cfg,
        std::move(client),
        std::make_unique<UdpLink>(mustParseUri("udp://127.0.0.1:" + std::to_string(gcs_port))));

    mavlink_status_t srv_tx_status{};
    ASSERT_TRUE(server.writeAll(serializeMsg(makeVehicleHeartbeat(srv_tx_status)), err)) << err;

    mavlink_message_t gcs_rx_buf{};
    mavlink_status_t gcs_rx_status{};
    std::vector<mavlink_message_t> gcs_received;
    std::int64_t now_ms = 2000;
    for (int i = 0; i < 60 && gcs_received.empty(); ++i) {
        router.step(now_ms);
        drainMavlinkFromLink(*gcs_listener, gcs_rx_buf, gcs_rx_status, gcs_received);
        now_ms += 10;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(gcs_received.size(), 1U);
    EXPECT_EQ(gcs_received[0].msgid, MAVLINK_MSG_ID_HEARTBEAT);

    // GCS sends command back -> router -> TCP client -> TCP server
    mavlink_status_t gcs_tx_status{};
    ASSERT_TRUE(
        gcs_listener->writeAll(serializeMsg(makeGcsCommandLong(gcs_tx_status, 176)), err))
        << err;

    mavlink_message_t srv_rx_buf{};
    mavlink_status_t srv_rx_status{};
    std::vector<mavlink_message_t> srv_received;
    for (int i = 0; i < 60 && srv_received.empty(); ++i) {
        router.step(now_ms);
        drainMavlinkFromLink(server, srv_rx_buf, srv_rx_status, srv_received);
        now_ms += 10;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(srv_received.size(), 1U);
    EXPECT_EQ(srv_received[0].msgid, MAVLINK_MSG_ID_COMMAND_LONG);

    // Client disconnect & reconnect recovery on TcpServer (listener must remain open!)
    {
        TcpLink temp_client(mustParseUri("tcp://127.0.0.1:" + std::to_string(port)));
        ASSERT_TRUE(temp_client.open());
        for (int i = 0; i < 50; ++i) {
            EXPECT_GE(server.readSome(scratch, err), 0) << err;
            EXPECT_GE(temp_client.readSome(scratch, err), 0) << err;
            if (server.hasClient() && temp_client.state() == LinkState::Connected) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_TRUE(server.hasClient());
        temp_client.close();

        for (int i = 0; i < 50 && server.hasClient(); ++i) {
            EXPECT_GE(server.readSome(scratch, err), 0) << err;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        EXPECT_FALSE(server.hasClient());
        EXPECT_TRUE(server.isOpen());
        EXPECT_TRUE(server.writeAll(idle_bytes, err)) << err;

        // Reconnect another client to the same TcpServer listener
        TcpLink client2(mustParseUri("tcp://127.0.0.1:" + std::to_string(port)));
        ASSERT_TRUE(client2.open());
        for (int i = 0; i < 50; ++i) {
            EXPECT_GE(server.readSome(scratch, err), 0) << err;
            EXPECT_GE(client2.readSome(scratch, err), 0) << err;
            if (server.hasClient() && client2.state() == LinkState::Connected) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_TRUE(server.hasClient());
        ASSERT_EQ(client2.state(), LinkState::Connected);

        const std::array<std::uint8_t, 5> hello{'H', 'E', 'L', 'L', 'O'};
        EXPECT_TRUE(client2.writeAll(hello, err)) << err;
        std::vector<std::uint8_t> got;
        for (int i = 0; i < 50 && got.size() < hello.size(); ++i) {
            const std::ptrdiff_t n = server.readSome(scratch, err);
            EXPECT_GE(n, 0) << err;
            if (n > 0) {
                got.insert(got.end(), scratch.begin(), scratch.begin() + n);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_EQ(got.size(), hello.size());
        EXPECT_TRUE(std::equal(got.begin(), got.end(), hello.begin()));
    }

    // Connecting to an unused TCP port must fail non-blockingly without hanging
    {
        const std::uint16_t closed_port = allocateUnusedTcpPort();
        TcpLink dead_client(mustParseUri("tcp://127.0.0.1:" + std::to_string(closed_port)));
        if (dead_client.open()) {
            bool failed = false;
            for (int i = 0; i < 250; ++i) {
                const std::ptrdiff_t n = dead_client.readSome(scratch, err);
                if (n < 0) {
                    failed = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            EXPECT_TRUE(failed);
        }
        EXPECT_FALSE(dead_client.isOpen());
        EXPECT_EQ(dead_client.state(), LinkState::Error);
    }
}

TEST(LoopbackLinksTest, SerialLinkHandlesMissingPortAndAutoScanGracefully) {
    {
        SerialLink missing_win(mustParseUri("serial://SAR_NONEXISTENT_COM_999:115200"));
        EXPECT_FALSE(missing_win.open());
        EXPECT_FALSE(missing_win.isOpen());
        EXPECT_EQ(missing_win.state(), LinkState::Error);
        EXPECT_TRUE(missing_win.activeDevice().empty());
        EXPECT_FALSE(missing_win.description().empty());

        std::array<std::uint8_t, 64> buf{};
        std::string err;
        EXPECT_EQ(missing_win.readSome(buf, err), -1);
        EXPECT_FALSE(err.empty());
        err.clear();
        EXPECT_FALSE(missing_win.writeAll(buf, err));
        EXPECT_FALSE(err.empty());
    }

    {
        SerialLink missing_posix(mustParseUri("serial:///dev/ttySAR_NONEXISTENT_999:921600"));
        EXPECT_FALSE(missing_posix.open());
        EXPECT_FALSE(missing_posix.isOpen());
        EXPECT_EQ(missing_posix.state(), LinkState::Error);
    }

    const auto candidates = SerialLink::candidateDevicesForAuto();
    for (const auto& dev : candidates) {
        EXPECT_FALSE(dev.empty());
    }

    {
        SerialLink auto_link(mustParseUri("serial://auto:115200"));
        const bool opened = auto_link.open();
        if (opened) {
            EXPECT_TRUE(auto_link.isOpen());
            EXPECT_EQ(auto_link.state(), LinkState::Connected);
            EXPECT_FALSE(auto_link.activeDevice().empty());
            auto_link.close();
            EXPECT_FALSE(auto_link.isOpen());
            EXPECT_EQ(auto_link.state(), LinkState::Disconnected);
        } else {
            EXPECT_FALSE(auto_link.isOpen());
            EXPECT_EQ(auto_link.state(), LinkState::Error);
            EXPECT_TRUE(auto_link.activeDevice().empty());
        }
    }
}

TEST(LoopbackLinksTest, UdpLinkRejectsOversizedDatagramWithoutTruncating) {
    const std::uint16_t port = allocateUnusedUdpPort();
    UdpLink sender(mustParseUri("udp://127.0.0.1:" + std::to_string(port)));
    ASSERT_TRUE(sender.open());

    std::vector<std::uint8_t> oversized(65508U, 0xAB);
    std::string err;
    EXPECT_FALSE(sender.writeAll(oversized, err));
    EXPECT_FALSE(err.empty());
    EXPECT_TRUE(sender.isOpen());
}

} // namespace
