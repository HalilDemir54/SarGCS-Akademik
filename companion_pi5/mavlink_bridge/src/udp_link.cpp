#include "sar_bridge/udp_link.hpp"

#include <cstring>
#include <string>
#include <utility>

#include "socket_platform.hpp"

namespace sar::bridge {

struct UdpLink::Impl {
    explicit Impl(LinkEndpoint ep) : endpoint(std::move(ep)) {}

    LinkEndpoint endpoint;
    LinkState state{LinkState::Disconnected};
    detail::SocketHandle sock;
    std::uint16_t bound_port{0};
    bool has_peer{false};
    sockaddr_storage peer_addr{};
    detail::SockLen peer_len{0};

    void closeWithState(LinkState next_state) noexcept {
        sock.reset();
        bound_port = 0;
        has_peer = false;
        std::memset(&peer_addr, 0, sizeof(peer_addr));
        peer_len = 0;
        state = next_state;
    }
};

UdpLink::UdpLink(LinkEndpoint endpoint)
    : impl_(std::make_unique<Impl>(std::move(endpoint))) {}

UdpLink::~UdpLink() = default;

bool UdpLink::open() {
    impl_->closeWithState(LinkState::Disconnected);

    if (impl_->endpoint.scheme != LinkScheme::Udp &&
        impl_->endpoint.scheme != LinkScheme::UdpListen) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    std::string err;
    if (!detail::ensureNetworkReady(err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    detail::ResolvedAddress bind_addr{};
    detail::ResolvedAddress peer_addr{};
    bool pre_populated_peer = false;

    if (impl_->endpoint.scheme == LinkScheme::Udp) {
        if (impl_->endpoint.host.empty() || impl_->endpoint.port == 0U) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        if (!detail::resolveEndpointAddress(
                impl_->endpoint.host, impl_->endpoint.port, false, peer_addr, err)) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        bind_addr = detail::makeWildcardAddress(peer_addr.family, 0);
        pre_populated_peer = true;
    } else {
        if (!detail::resolveEndpointAddress(
                impl_->endpoint.host, impl_->endpoint.port, true, bind_addr, err)) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        if (!impl_->endpoint.peer_host.empty() && impl_->endpoint.peer_port > 0U) {
            if (!detail::resolveEndpointAddress(
                    impl_->endpoint.peer_host, impl_->endpoint.peer_port, false, peer_addr, err) ||
                peer_addr.family != bind_addr.family) {
                impl_->closeWithState(LinkState::Error);
                return false;
            }
            pre_populated_peer = true;
        }
    }

    detail::SocketHandle candidate(::socket(bind_addr.family, SOCK_DGRAM, IPPROTO_UDP));
    if (!candidate.valid()) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (!detail::setReuseAddr(candidate.get(), err) ||
        !detail::setNonBlocking(candidate.get(), err) ||
        !detail::disableUdpConnReset(candidate.get(), err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (::bind(candidate.get(),
               reinterpret_cast<const sockaddr*>(&bind_addr.storage),
               bind_addr.length) != 0) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    impl_->bound_port = detail::queryBoundPort(candidate.get());
    impl_->sock = std::move(candidate);
    impl_->has_peer = pre_populated_peer;
    if (pre_populated_peer) {
        impl_->peer_addr = peer_addr.storage;
        impl_->peer_len = peer_addr.length;
    }
    impl_->state = LinkState::Connected;
    return true;
}

void UdpLink::close() {
    impl_->closeWithState(LinkState::Disconnected);
}

bool UdpLink::isOpen() const noexcept {
    return impl_->sock.valid() && impl_->state == LinkState::Connected;
}

LinkState UdpLink::state() const noexcept {
    return impl_->state;
}

std::string UdpLink::description() const {
    return formatLinkUri(impl_->endpoint);
}

std::uint16_t UdpLink::boundPort() const noexcept {
    return impl_->bound_port;
}

bool UdpLink::hasPeer() const noexcept {
    return impl_->has_peer;
}

std::ptrdiff_t UdpLink::readSome(std::span<std::uint8_t> out, std::string& error_out) {
    if (!isOpen()) {
        error_out = "UDP link is not open";
        return -1;
    }
    if (out.empty()) {
        return 0;
    }

    for (int attempt = 0; attempt < 16; ++attempt) {
        sockaddr_storage sender{};
        detail::SockLen sender_len = static_cast<detail::SockLen>(sizeof(sender));
        const std::ptrdiff_t n = detail::socketRecvFrom(
            impl_->sock.get(), out, sender, sender_len);
        if (n > 0) {
            if (impl_->endpoint.scheme == LinkScheme::UdpListen && !impl_->has_peer &&
                sender_len > 0) {
                impl_->peer_addr = sender;
                impl_->peer_len = sender_len;
                impl_->has_peer = true;
            }
            return n;
        }
        if (n == 0) {
            return 0;
        }
        const int err = detail::lastSocketError();
        if (detail::isWouldBlockError(err)) {
            return 0;
        }
        if (detail::isConnResetError(err) || detail::isInterruptedError(err)) {
            continue;
        }
        error_out = "UDP recvfrom failed: " + detail::formatSystemError(err);
        impl_->closeWithState(LinkState::Error);
        return -1;
    }
    return 0;
}

bool UdpLink::writeAll(std::span<const std::uint8_t> data, std::string& error_out) {
    if (!isOpen()) {
        error_out = "UDP link is not open";
        return false;
    }
    constexpr std::size_t kMaxUdpPayloadBytes = 65507;
    if (data.size() > kMaxUdpPayloadBytes) {
        error_out = "UDP datagram exceeds maximum payload size (65507 bytes)";
        return false;
    }
    if (data.empty() || !impl_->has_peer) {
        return true;
    }

    const std::ptrdiff_t sent = detail::socketSendTo(
        impl_->sock.get(), data, impl_->peer_addr, impl_->peer_len);
    if (sent >= 0) {
        return true;
    }

    const int err = detail::lastSocketError();
    if (detail::isWouldBlockError(err) || detail::isConnResetError(err) ||
        detail::isInterruptedError(err)) {
        return true;
    }

    error_out = "UDP sendto failed: " + detail::formatSystemError(err);
    impl_->closeWithState(LinkState::Error);
    return false;
}

} // namespace sar::bridge
