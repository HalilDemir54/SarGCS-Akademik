#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "sar_bridge/bridge_config.hpp"
#include "sar_bridge/link.hpp"
#include "sar_bridge/link_uri.hpp"
#include "sar_bridge/mavlink_router.hpp"
#include "sar_bridge/rpc_server.hpp"
#include "sar_bridge/serial_link.hpp"
#include "sar_bridge/tcp_link.hpp"
#include "sar_bridge/udp_link.hpp"

namespace {

std::atomic<bool> g_stop{false};
static_assert(std::atomic<bool>::is_always_lock_free, "g_stop must be lock-free");

void printUsage(std::string_view program_name) {
    std::cout << "Usage: " << program_name << " [options]\n\n"
              << "Qt-free C++20 MAVLink v2 router and telemetry RPC bridge for Raspberry Pi 5.\n\n"
              << "Options:\n"
              << "  -h, --help                Show this help message and exit\n"
              << "      --config <path>       Load JSON configuration file (CLI flags override JSON)\n"
              << "      --fc-uri <uri>        Flight controller link URI (default: serial://auto:115200)\n"
              << "                            Examples: serial:///dev/ttyAMA0:921600, serial://COM3:115200,\n"
              << "                                      tcp://127.0.0.1:5760, udp-listen://0.0.0.0:14541\n"
              << "      --gcs <uri>           GCS link URI (default: udp://127.0.0.1:14550)\n"
              << "                            Supports udp://, udp-listen://, tcp://, tcp-server://\n"
              << "      --vision <uri>        Local Vision link URI (default: udp://127.0.0.1:14540;\n"
              << "                            pass \"\" to disable Vision link)\n"
              << "      --vision-writable     Disable vision_read_only safety guard (allow upstream writes)\n"
              << "      --extra-out <uri>     Repeatable extra GCS/SITL mirror output URI\n"
              << "      --rpc-port <port>     Local UDP JSON RPC port (default: 14542; 0 disables RPC)\n"
              << "      --rpc-host <host>     Local UDP JSON RPC bind host (default: 127.0.0.1)\n"
              << "      --sysid <1..255>      Companion MAVLink system ID (default: 42)\n"
              << "      --compid <1..255>     Companion MAVLink component ID (default: 191)\n"
              << "      --no-companion-hb     Disable 1 Hz companion HEARTBEAT emission\n"
              << "      --duration-ms <ms>    Exit cleanly after <ms> milliseconds (default: 0 = until signal)\n"
              << "      --verbose             Print startup configuration and periodic health summary\n";
}

[[nodiscard]] std::unique_ptr<sar::bridge::IByteLink> makeLinkFromUri(
    const std::string& uri,
    std::string& error_out) {
    const auto parsed = sar::bridge::parseLinkUri(uri);
    if (!parsed.ok()) {
        error_out = parsed.error.message;
        return nullptr;
    }

    const sar::bridge::LinkEndpoint& ep = *parsed.value;
    switch (ep.scheme) {
        case sar::bridge::LinkScheme::Serial:
            return std::make_unique<sar::bridge::SerialLink>(ep);
        case sar::bridge::LinkScheme::Udp:
        case sar::bridge::LinkScheme::UdpListen:
            return std::make_unique<sar::bridge::UdpLink>(ep);
        case sar::bridge::LinkScheme::Tcp:
        case sar::bridge::LinkScheme::TcpServer:
            return std::make_unique<sar::bridge::TcpLink>(ep);
    }

    error_out = "Unsupported link scheme in URI: " + uri;
    return nullptr;
}

} // namespace

extern "C" void handleSignal(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

int main(int argc, char** argv) {
    const std::string_view prog_name =
        (argc > 0 && argv != nullptr && argv[0] != nullptr && argv[0][0] != '\0')
            ? std::string_view(argv[0])
            : std::string_view("sar_mav_bridge");

    const auto cfg_res = sar::bridge::parseBridgeArgs(argc, argv);
    if (!cfg_res.ok()) {
        std::cerr << "[sar_mav_bridge] Configuration error: " << cfg_res.error.message << '\n';
        return 2;
    }

    const sar::bridge::BridgeConfig& cfg = *cfg_res.value;
    if (cfg.show_help) {
        printUsage(prog_name);
        return 0;
    }

    std::string link_err;
    auto fc_link = makeLinkFromUri(cfg.fc_uri, link_err);
    if (!fc_link) {
        std::cerr << "[sar_mav_bridge] Invalid FC link (" << cfg.fc_uri << "): " << link_err << '\n';
        return 2;
    }

    auto gcs_link = makeLinkFromUri(cfg.gcs_uri, link_err);
    if (!gcs_link) {
        std::cerr << "[sar_mav_bridge] Invalid GCS link (" << cfg.gcs_uri << "): " << link_err << '\n';
        return 2;
    }

    std::unique_ptr<sar::bridge::IByteLink> vision_link;
    if (!cfg.vision_uri.empty()) {
        vision_link = makeLinkFromUri(cfg.vision_uri, link_err);
        if (!vision_link) {
            std::cerr << "[sar_mav_bridge] Invalid Vision link (" << cfg.vision_uri
                      << "): " << link_err << '\n';
            return 2;
        }
    }

    std::vector<std::unique_ptr<sar::bridge::IByteLink>> extra_links;
    extra_links.reserve(cfg.extra_out_uris.size());
    for (const auto& extra_uri : cfg.extra_out_uris) {
        auto extra_link = makeLinkFromUri(extra_uri, link_err);
        if (!extra_link) {
            std::cerr << "[sar_mav_bridge] Invalid extra output link (" << extra_uri
                      << "): " << link_err << '\n';
            return 2;
        }
        extra_links.push_back(std::move(extra_link));
    }

    sar::bridge::MavlinkRouter router(
        cfg,
        std::move(fc_link),
        std::move(gcs_link),
        std::move(vision_link),
        std::move(extra_links));

    std::optional<sar::bridge::RpcServer> rpc_server;
    if (cfg.rpc_port > 0U) {
        rpc_server.emplace(cfg.rpc_bind_host, cfg.rpc_port);
        std::string rpc_err;
        if (!rpc_server->start(rpc_err)) {
            std::cerr << "[sar_mav_bridge] Failed to start UDP RPC server on "
                      << cfg.rpc_bind_host << ':' << cfg.rpc_port << ": " << rpc_err << '\n';
            return 1;
        }
    }

    std::signal(SIGINT, handleSignal);
#ifdef SIGTERM
    std::signal(SIGTERM, handleSignal);
#endif

    if (cfg.verbose) {
        std::cout << "[sar_mav_bridge] starting"
                  << " fc=" << cfg.fc_uri
                  << " gcs=" << cfg.gcs_uri
                  << " vision=" << (cfg.vision_uri.empty() ? "disabled" : cfg.vision_uri)
                  << " vision_read_only=" << (cfg.vision_read_only ? "true" : "false")
                  << " rpc=" << (rpc_server ? (cfg.rpc_bind_host + ":" + std::to_string(rpc_server->boundPort())) : "disabled")
                  << " sysid=" << static_cast<unsigned int>(cfg.companion_sysid)
                  << " compid=" << static_cast<unsigned int>(cfg.companion_compid)
                  << std::endl;
    }

    const auto steadyNowMs = []() noexcept -> std::int64_t {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
        return ms < 0 ? std::int64_t{0} : static_cast<std::int64_t>(ms);
    };

    const std::int64_t start_mono_ms = steadyNowMs();
    std::int64_t last_verbose_ms = -2000;

    while (!g_stop.load(std::memory_order_relaxed)) {
        const std::int64_t now_mono_ms = steadyNowMs();
        const std::int64_t elapsed_ms = now_mono_ms - start_mono_ms;

        router.step(now_mono_ms);

        if (rpc_server && rpc_server->isRunning()) {
            const sar::bridge::RouterStats stats = router.stats(now_mono_ms);
            (void)rpc_server->pollAndServe(
                router.telemetryBuffer(), stats, cfg.fc_uri, now_mono_ms);
        }

        if (cfg.verbose && (elapsed_ms - last_verbose_ms) >= 2000) {
            last_verbose_ms = elapsed_ms;
            const sar::bridge::RouterStats stats = router.stats(now_mono_ms);
            std::cout << "[sar_mav_bridge] fc=" << (stats.fc_connected ? "up" : "down")
                      << " mavlink=" << (stats.mavlink_ok ? "ok" : "wait")
                      << " sysid=" << static_cast<unsigned int>(stats.vehicle_sysid)
                      << " rx=" << stats.rx_packets
                      << " tx=" << stats.tx_packets
                      << " drop=" << stats.dropped_packets
                      << " loss=" << std::fixed << std::setprecision(2) << stats.packet_loss_pct << '%'
                      << " rx_hz=" << std::setprecision(1) << stats.rx_hz
                      << " rej_vis=" << stats.rejected_vision_packets
                      << " pose_buf=" << stats.pose_buffer_size
                      << std::endl;
        }

        if (g_stop.load(std::memory_order_relaxed) ||
            (cfg.duration_ms > 0U &&
             elapsed_ms >= static_cast<std::int64_t>(cfg.duration_ms))) {
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    if (rpc_server) {
        rpc_server->stop();
    }

    return 0;
}
