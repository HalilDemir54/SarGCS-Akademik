#include "sar_bridge/rpc_server.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include <nlohmann/json.hpp>

#include "socket_platform.hpp"

namespace sar::bridge {
namespace {

constexpr std::size_t kMaxRequestsPerPoll = 64;
constexpr std::size_t kUdpRxScratchBytes = 65536;

void copyReqIdIfPresent(const nlohmann::json& req, nlohmann::json& resp) {
    if (req.contains("req_id")) {
        resp["req_id"] = req["req_id"];
    }
}

[[nodiscard]] nlohmann::json makeErrorResponse(const std::string& message,
                                               const nlohmann::json* req = nullptr) {
    nlohmann::json resp;
    resp["ok"] = false;
    resp["error"] = message;
    if (req != nullptr && req->is_object()) {
        copyReqIdIfPresent(*req, resp);
    }
    return resp;
}

[[nodiscard]] nlohmann::json handlePoseAtCommand(const nlohmann::json& req,
                                                 const TelemetryBuffer& telemetry,
                                                 std::int64_t now_mono_ms) {
    std::int64_t query_ts = now_mono_ms;
    if (req.contains("ts_mono_ms")) {
        const auto& ts_val = req["ts_mono_ms"];
        if (!ts_val.is_number_integer()) {
            return makeErrorResponse("Field 'ts_mono_ms' must be an integer", &req);
        }
        if (ts_val.is_number_unsigned()) {
            const auto u = ts_val.get<std::uint64_t>();
            if (u > static_cast<std::uint64_t>((std::numeric_limits<std::int64_t>::max)())) {
                return makeErrorResponse("Field 'ts_mono_ms' is out of range", &req);
            }
            query_ts = static_cast<std::int64_t>(u);
        } else {
            query_ts = ts_val.get<std::int64_t>();
        }
    }

    const auto pose_res = telemetry.queryPoseAt(query_ts);
    if (!pose_res.ok()) {
        return makeErrorResponse(pose_res.error.message, &req);
    }

    nlohmann::json resp;
    resp["ok"] = true;
    copyReqIdIfPresent(req, resp);
    resp["ts_mono_ms"] = pose_res.value->query_ts_mono_ms;
    resp["interpolated"] = pose_res.value->interpolated;
    resp["nearest_sample_age_ms"] = pose_res.value->nearest_sample_age_ms;
    resp["bracket_span_ms"] = pose_res.value->bracket_span_ms;
    resp["pose"] = {
        {"lat_deg", pose_res.value->pose.lat_deg},
        {"lon_deg", pose_res.value->pose.lon_deg},
        {"rel_alt_m", pose_res.value->pose.rel_alt_m},
        {"yaw_deg", pose_res.value->pose.yaw_deg},
        {"roll_deg", pose_res.value->pose.roll_deg},
        {"pitch_deg", pose_res.value->pose.pitch_deg},
    };
    return resp;
}

[[nodiscard]] nlohmann::json handleHealthCommand(const nlohmann::json& req,
                                                 const RouterStats& router_stats,
                                                 const std::string& fc_uri) {
    nlohmann::json resp;
    resp["ok"] = true;
    copyReqIdIfPresent(req, resp);
    resp["fc_uri"] = fc_uri;
    resp["fc_connected"] = router_stats.fc_connected;
    resp["mavlink_ok"] = router_stats.mavlink_ok;
    resp["vehicle_sysid"] = router_stats.vehicle_sysid;
    resp["vehicle_compid"] = router_stats.vehicle_compid;
    resp["last_vehicle_hb_age_ms"] = router_stats.last_vehicle_hb_age_ms;
    resp["rx_packets"] = router_stats.rx_packets;
    resp["tx_packets"] = router_stats.tx_packets;
    resp["dropped_packets"] = router_stats.dropped_packets;
    resp["rejected_vision_packets"] = router_stats.rejected_vision_packets;
    resp["packet_loss_pct"] = router_stats.packet_loss_pct;
    resp["rx_hz"] = router_stats.rx_hz;
    resp["pose_buffer_size"] = router_stats.pose_buffer_size;
    resp["uptime_ms"] = router_stats.uptime_ms;
    return resp;
}

[[nodiscard]] nlohmann::json dispatchRequest(std::string_view raw_json,
                                             const TelemetryBuffer& telemetry,
                                             const RouterStats& router_stats,
                                             const std::string& fc_uri,
                                             std::int64_t now_mono_ms) {
    if (raw_json.size() > RpcServer::kMaxRequestBytes) {
        return makeErrorResponse("Request exceeds max size (" +
                                 std::to_string(RpcServer::kMaxRequestBytes) + " bytes)");
    }

    const nlohmann::json req = nlohmann::json::parse(
        raw_json.begin(), raw_json.end(), nullptr, false);
    if (req.is_discarded() || !req.is_object()) {
        return makeErrorResponse("Invalid JSON request");
    }

    if (!req.contains("cmd") || !req["cmd"].is_string()) {
        return makeErrorResponse("Missing or invalid 'cmd' field", &req);
    }

    const std::string cmd = req["cmd"].get<std::string>();
    if (cmd == "pose_at") {
        return handlePoseAtCommand(req, telemetry, now_mono_ms);
    }
    if (cmd == "health") {
        return handleHealthCommand(req, router_stats, fc_uri);
    }
    return makeErrorResponse("Unknown RPC command: " + cmd, &req);
}

} // namespace

struct RpcServer::Impl {
    Impl(std::string host, std::uint16_t p)
        : bind_host(host.empty() ? std::string("127.0.0.1") : std::move(host)),
          port(p) {}

    std::string bind_host;
    std::uint16_t port{14542};
    std::uint16_t bound_port{0};
    bool running{false};
    detail::SocketHandle sock;
    std::array<std::uint8_t, kUdpRxScratchBytes> rx_buf{};

    void stopInternal() noexcept {
        sock.reset();
        bound_port = 0;
        running = false;
    }

    void sendReply(const sockaddr_storage& dest,
                   detail::SockLen dest_len,
                   const nlohmann::json& resp) {
        if (!sock.valid() || dest_len == 0) {
            return;
        }
        const std::string serialized =
            resp.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        const std::span<const std::uint8_t> bytes(
            reinterpret_cast<const std::uint8_t*>(serialized.data()),
            serialized.size());
        (void)detail::socketSendTo(sock.get(), bytes, dest, dest_len);
    }
};

RpcServer::RpcServer(std::string bind_host, std::uint16_t port)
    : impl_(std::make_unique<Impl>(std::move(bind_host), port)) {}

RpcServer::~RpcServer() = default;

bool RpcServer::start(std::string& error_out) {
    impl_->stopInternal();

    if (!detail::ensureNetworkReady(error_out)) {
        return false;
    }

    detail::ResolvedAddress bind_addr{};
    if (!detail::resolveEndpointAddress(
            impl_->bind_host, impl_->port, true, bind_addr, error_out)) {
        return false;
    }

    detail::SocketHandle candidate(::socket(bind_addr.family, SOCK_DGRAM, IPPROTO_UDP));
    if (!candidate.valid()) {
        error_out = "Failed to create RPC UDP socket: " +
                    detail::formatSystemError(detail::lastSocketError());
        return false;
    }

    if (!detail::setReuseAddr(candidate.get(), error_out) ||
        !detail::setNonBlocking(candidate.get(), error_out) ||
        !detail::disableUdpConnReset(candidate.get(), error_out)) {
        return false;
    }

    if (::bind(candidate.get(),
               reinterpret_cast<const sockaddr*>(&bind_addr.storage),
               bind_addr.length) != 0) {
        error_out = "bind() failed on RPC server: " +
                    detail::formatSystemError(detail::lastSocketError());
        return false;
    }

    impl_->bound_port = detail::queryBoundPort(candidate.get());
    impl_->sock = std::move(candidate);
    impl_->running = true;
    return true;
}

void RpcServer::stop() noexcept {
    impl_->stopInternal();
}

bool RpcServer::isRunning() const noexcept {
    return impl_->running && impl_->sock.valid();
}

std::uint16_t RpcServer::boundPort() const noexcept {
    return impl_->bound_port;
}

std::size_t RpcServer::pollAndServe(const TelemetryBuffer& telemetry,
                                    const RouterStats& router_stats,
                                    const std::string& fc_uri,
                                    std::int64_t now_mono_ms) {
    if (!isRunning()) {
        return 0;
    }

    std::size_t served = 0;
    std::size_t attempts = 0;
    constexpr std::size_t kMaxAttemptsPerPoll = kMaxRequestsPerPoll * 4U;
    while (served < kMaxRequestsPerPoll && attempts < kMaxAttemptsPerPoll) {
        ++attempts;
        sockaddr_storage sender{};
        detail::SockLen sender_len = static_cast<detail::SockLen>(sizeof(sender));
        const std::ptrdiff_t n = detail::socketRecvFrom(
            impl_->sock.get(), impl_->rx_buf, sender, sender_len);
        if (n < 0) {
            const int err = detail::lastSocketError();
            if (detail::isWouldBlockError(err)) {
                break;
            }
            if (detail::isConnResetError(err) || detail::isInterruptedError(err)) {
                continue;
            }
            if (detail::isMsgSizeError(err)) {
                if (sender_len > 0) {
                    impl_->sendReply(
                        sender,
                        sender_len,
                        makeErrorResponse("Request exceeds max size (" +
                                          std::to_string(kMaxRequestBytes) + " bytes)"));
                    ++served;
                }
                continue;
            }
            impl_->stopInternal();
            break;
        }
        if (n == 0) {
            continue;
        }

        const std::string_view raw_json(
            reinterpret_cast<const char*>(impl_->rx_buf.data()),
            static_cast<std::size_t>(n));
        const nlohmann::json resp = dispatchRequest(
            raw_json, telemetry, router_stats, fc_uri, now_mono_ms);
        impl_->sendReply(sender, sender_len, resp);
        ++served;
    }
    return served;
}

} // namespace sar::bridge
