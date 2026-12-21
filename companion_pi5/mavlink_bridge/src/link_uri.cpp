#include "sar_bridge/link_uri.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace sar::bridge {
namespace {

constexpr std::uint32_t kMinBaudRate = 1200;
constexpr std::uint32_t kMaxBaudRate = 4000000;

[[nodiscard]] bool isAsciiWhitespace(char ch) noexcept {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n' || ch == '\v' || ch == '\f';
}

[[nodiscard]] std::string_view trimAscii(std::string_view sv) noexcept {
    while (!sv.empty() && isAsciiWhitespace(sv.front())) {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && isAsciiWhitespace(sv.back())) {
        sv.remove_suffix(1);
    }
    return sv;
}

[[nodiscard]] bool containsInvalidHostChars(std::string_view host) noexcept {
    for (const char ch : host) {
        if (isAsciiWhitespace(ch) || ch == '/' || ch == '?' || ch == '#') {
            return true;
        }
    }
    return false;
}

[[nodiscard]] bool parseStrictUint64(std::string_view sv, std::uint64_t& out) noexcept {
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

[[nodiscard]] bool parsePort(std::string_view sv, std::uint16_t& port_out) noexcept {
    std::uint64_t parsed = 0;
    if (!parseStrictUint64(sv, parsed)) {
        return false;
    }
    if (parsed < 1 || parsed > std::numeric_limits<std::uint16_t>::max()) {
        return false;
    }
    port_out = static_cast<std::uint16_t>(parsed);
    return true;
}

[[nodiscard]] sar::Result<LinkEndpoint> parseHostPortEndpoint(LinkScheme scheme,
                                                              std::string_view host_port_sv) {
    if (host_port_sv.empty()) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Missing host:port in URI");
    }

    std::string_view host_sv;
    std::string_view port_sv;

    if (host_port_sv.front() == '[') {
        const auto close_bracket = host_port_sv.find(']');
        if (close_bracket == std::string_view::npos || close_bracket + 1 >= host_port_sv.size() ||
            host_port_sv[close_bracket + 1] != ':') {
            return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "Malformed bracketed host:port");
        }
        host_sv = host_port_sv.substr(1, close_bracket - 1);
        port_sv = host_port_sv.substr(close_bracket + 2);
    } else {
        const auto colon_pos = host_port_sv.find(':');
        if (colon_pos == std::string_view::npos ||
            host_port_sv.find(':', colon_pos + 1) != std::string_view::npos) {
            return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "Expected host:port");
        }
        host_sv = host_port_sv.substr(0, colon_pos);
        port_sv = host_port_sv.substr(colon_pos + 1);
    }

    if (host_sv.empty() || containsInvalidHostChars(host_sv)) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Invalid or empty host in URI");
    }

    std::uint16_t port = 0;
    if (!parsePort(port_sv, port)) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Invalid port (must be 1..65535)");
    }

    LinkEndpoint ep{};
    ep.scheme = scheme;
    ep.host = std::string(host_sv);
    ep.port = port;
    return sar::Result<LinkEndpoint>::makeOk(std::move(ep));
}

[[nodiscard]] sar::Result<LinkEndpoint> parseSerialUri(std::string_view rest) {
    if (rest.empty() || rest.find('?') != std::string_view::npos ||
        rest.find('#') != std::string_view::npos) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Invalid serial URI");
    }

    std::string_view device_sv = rest;
    std::string_view baud_sv;
    bool has_baud = false;

    const auto colon_pos = rest.find(':');
    if (colon_pos != std::string_view::npos) {
        if (rest.find(':', colon_pos + 1) != std::string_view::npos) {
            return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "Unexpected extra ':' in serial URI");
        }
        device_sv = rest.substr(0, colon_pos);
        baud_sv = rest.substr(colon_pos + 1);
        has_baud = true;
    }

    if (device_sv.empty() || device_sv == "/") {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Serial device cannot be empty");
    }
    for (const char ch : device_sv) {
        if (isAsciiWhitespace(ch)) {
            return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                      "Serial device contains whitespace");
        }
    }

    std::uint32_t baud = 115200;
    if (has_baud) {
        std::uint64_t parsed_baud = 0;
        if (!parseStrictUint64(baud_sv, parsed_baud) || parsed_baud < kMinBaudRate ||
            parsed_baud > kMaxBaudRate) {
            return sar::Result<LinkEndpoint>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Invalid serial baud rate (must be 1200..4000000)");
        }
        baud = static_cast<std::uint32_t>(parsed_baud);
    } else if (device_sv.starts_with("/dev/ttyAMA")) {
        baud = 921600;
    }

    LinkEndpoint ep{};
    ep.scheme = LinkScheme::Serial;
    ep.serial_device = std::string(device_sv);
    ep.baud_rate = baud;
    ep.serial_auto = (ep.serial_device == "auto");
    return sar::Result<LinkEndpoint>::makeOk(std::move(ep));
}

[[nodiscard]] std::string formatHostPort(const std::string& host, std::uint16_t port) {
    std::string out;
    if (host.find(':') != std::string::npos) {
        out.reserve(host.size() + 10);
        out.push_back('[');
        out.append(host);
        out.push_back(']');
    } else {
        out.reserve(host.size() + 8);
        out.append(host);
    }
    out.push_back(':');
    out.append(std::to_string(port));
    return out;
}

} // namespace

sar::Result<LinkEndpoint> parseLinkUri(std::string_view uri) {
    const std::string_view trimmed = trimAscii(uri);
    if (trimmed.empty()) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Link URI cannot be empty");
    }

    const auto scheme_sep = trimmed.find("://");
    if (scheme_sep == std::string_view::npos || scheme_sep == 0) {
        return sar::Result<LinkEndpoint>::makeErr(sar::ErrorCode::InvalidFieldValue,
                                                  "Link URI must include '<scheme>://'");
    }

    const std::string_view scheme_sv = trimmed.substr(0, scheme_sep);
    const std::string_view rest = trimmed.substr(scheme_sep + 3);

    if (scheme_sv == "serial") {
        return parseSerialUri(rest);
    }

    LinkScheme scheme = LinkScheme::Udp;
    if (scheme_sv == "udp") {
        scheme = LinkScheme::Udp;
    } else if (scheme_sv == "udp-listen") {
        scheme = LinkScheme::UdpListen;
    } else if (scheme_sv == "tcp") {
        scheme = LinkScheme::Tcp;
    } else if (scheme_sv == "tcp-server") {
        scheme = LinkScheme::TcpServer;
    } else {
        return sar::Result<LinkEndpoint>::makeErr(
            sar::ErrorCode::InvalidFieldValue,
            "Unsupported link scheme: " + std::string(scheme_sv));
    }

    const auto query_pos = rest.find('?');
    if (scheme != LinkScheme::UdpListen) {
        if (query_pos != std::string_view::npos) {
            return sar::Result<LinkEndpoint>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Query parameters are only supported for udp-listen://");
        }
        return parseHostPortEndpoint(scheme, rest);
    }

    const std::string_view authority =
        (query_pos == std::string_view::npos) ? rest : rest.substr(0, query_pos);
    auto base_res = parseHostPortEndpoint(LinkScheme::UdpListen, authority);
    if (!base_res.ok()) {
        return base_res;
    }

    if (query_pos != std::string_view::npos) {
        const std::string_view query = rest.substr(query_pos + 1);
        constexpr std::string_view kPeerPrefix = "peer=";
        if (!query.starts_with(kPeerPrefix)) {
            return sar::Result<LinkEndpoint>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Malformed udp-listen query string (expected ?peer=host:port)");
        }
        const std::string_view peer_sv = query.substr(kPeerPrefix.size());
        auto peer_res = parseHostPortEndpoint(LinkScheme::Udp, peer_sv);
        if (!peer_res.ok()) {
            return sar::Result<LinkEndpoint>::makeErr(
                sar::ErrorCode::InvalidFieldValue,
                "Invalid udp-listen peer endpoint: " + peer_res.error.message);
        }
        base_res.value->peer_host = std::move(peer_res.value->host);
        base_res.value->peer_port = peer_res.value->port;
    }

    return base_res;
}

std::string formatLinkUri(const LinkEndpoint& ep) {
    switch (ep.scheme) {
    case LinkScheme::Serial: {
        const std::string& dev =
            (ep.serial_auto && ep.serial_device.empty()) ? std::string("auto") : ep.serial_device;
        return "serial://" + dev + ":" + std::to_string(ep.baud_rate);
    }
    case LinkScheme::Udp:
        return "udp://" + formatHostPort(ep.host, ep.port);
    case LinkScheme::UdpListen: {
        std::string out = "udp-listen://" + formatHostPort(ep.host, ep.port);
        if (!ep.peer_host.empty() && ep.peer_port > 0) {
            out += "?peer=" + formatHostPort(ep.peer_host, ep.peer_port);
        }
        return out;
    }
    case LinkScheme::Tcp:
        return "tcp://" + formatHostPort(ep.host, ep.port);
    case LinkScheme::TcpServer:
        return "tcp-server://" + formatHostPort(ep.host, ep.port);
    }
    return {};
}

} // namespace sar::bridge
