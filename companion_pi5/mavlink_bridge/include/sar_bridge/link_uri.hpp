#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "sar_protocol/error.hpp"

namespace sar::bridge {

enum class LinkScheme : std::uint8_t {
    Serial = 0,
    Udp,
    UdpListen,
    Tcp,
    TcpServer
};

struct LinkEndpoint {
    LinkScheme scheme{LinkScheme::Udp};
    std::string host;
    std::uint16_t port{0};
    std::string serial_device;
    std::uint32_t baud_rate{115200};
    bool serial_auto{false};
    std::string peer_host;
    std::uint16_t peer_port{0};
};

[[nodiscard]] sar::Result<LinkEndpoint> parseLinkUri(std::string_view uri);
[[nodiscard]] std::string formatLinkUri(const LinkEndpoint& ep);

} // namespace sar::bridge
