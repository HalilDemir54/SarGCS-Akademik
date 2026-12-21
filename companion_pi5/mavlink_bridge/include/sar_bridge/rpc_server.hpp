#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "sar_bridge/mavlink_router.hpp"
#include "sar_bridge/telemetry_buffer.hpp"

namespace sar::bridge {

class RpcServer final {
public:
    static constexpr std::size_t kMaxRequestBytes = 4096;

    explicit RpcServer(std::string bind_host = "127.0.0.1",
                       std::uint16_t port = 14542);
    ~RpcServer();

    RpcServer(const RpcServer&) = delete;
    RpcServer& operator=(const RpcServer&) = delete;

    [[nodiscard]] bool start(std::string& error_out);
    void stop() noexcept;
    [[nodiscard]] bool isRunning() const noexcept;
    [[nodiscard]] std::uint16_t boundPort() const noexcept;

    std::size_t pollAndServe(const TelemetryBuffer& telemetry,
                             const RouterStats& router_stats,
                             const std::string& fc_uri,
                             std::int64_t now_mono_ms);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace sar::bridge
