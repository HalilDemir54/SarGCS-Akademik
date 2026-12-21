#include "sar_bridge/tcp_link.hpp"

#include <string>
#include <utility>

#include "socket_platform.hpp"

namespace sar::bridge {

struct TcpLink::Impl {
    explicit Impl(LinkEndpoint ep) : endpoint(std::move(ep)) {}

    LinkEndpoint endpoint;
    LinkState state{LinkState::Disconnected};
    detail::SocketHandle sock;        // client socket (Tcp) or listening socket (TcpServer)
    detail::SocketHandle client_sock; // accepted client socket (TcpServer only)
    std::uint16_t bound_port{0};

    void closeWithState(LinkState next_state) noexcept {
        client_sock.reset();
        sock.reset();
        bound_port = 0;
        state = next_state;
    }

    [[nodiscard]] detail::PollConnectStatus advanceClientConnect(std::string& error_out) {
        if (state == LinkState::Connected) {
            return detail::PollConnectStatus::Connected;
        }
        if (state != LinkState::Connecting || !sock.valid()) {
            error_out = "TCP client is not connecting";
            return detail::PollConnectStatus::Failed;
        }

        const auto status = detail::pollNonBlockingConnect(sock.get(), error_out);
        if (status == detail::PollConnectStatus::Connected) {
            std::string opt_err;
            (void)detail::setTcpNoDelay(sock.get(), opt_err);
            bound_port = detail::queryBoundPort(sock.get());
            state = LinkState::Connected;
        } else if (status == detail::PollConnectStatus::Failed) {
            closeWithState(LinkState::Error);
        }
        return status;
    }

    [[nodiscard]] bool acceptPendingClients(std::string& error_out) {
        if (!sock.valid()) {
            error_out = "TCP server listener socket is not open";
            return false;
        }

        for (;;) {
            const detail::NativeSocket accepted = ::accept(sock.get(), nullptr, nullptr);
            if (accepted == detail::kInvalidSocket) {
                const int err = detail::lastSocketError();
                if (detail::isWouldBlockError(err)) {
                    return true;
                }
                if (detail::isInterruptedError(err) ||
                    detail::isTransientAcceptError(err)) {
                    continue;
                }
                error_out = "TCP accept failed: " + detail::formatSystemError(err);
                closeWithState(LinkState::Error);
                return false;
            }

            detail::SocketHandle next_client(accepted);
            std::string opt_err;
            if (!detail::setNonBlocking(next_client.get(), opt_err) ||
                !detail::setTcpNoDelay(next_client.get(), opt_err)) {
                continue;
            }
            client_sock = std::move(next_client);
        }
    }
};

TcpLink::TcpLink(LinkEndpoint endpoint)
    : impl_(std::make_unique<Impl>(std::move(endpoint))) {}

TcpLink::~TcpLink() = default;

bool TcpLink::open() {
    impl_->closeWithState(LinkState::Disconnected);

    if (impl_->endpoint.scheme != LinkScheme::Tcp &&
        impl_->endpoint.scheme != LinkScheme::TcpServer) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    std::string err;
    if (!detail::ensureNetworkReady(err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (impl_->endpoint.scheme == LinkScheme::Tcp) {
        if (impl_->endpoint.host.empty() || impl_->endpoint.port == 0U) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }

        detail::ResolvedAddress remote_addr{};
        if (!detail::resolveEndpointAddress(
                impl_->endpoint.host, impl_->endpoint.port, false, remote_addr, err)) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }

        detail::SocketHandle candidate(::socket(remote_addr.family, SOCK_STREAM, IPPROTO_TCP));
        if (!candidate.valid() ||
            !detail::setNonBlocking(candidate.get(), err) ||
            !detail::setTcpNoDelay(candidate.get(), err)) {
            impl_->closeWithState(LinkState::Error);
            return false;
        }

        const int rc = ::connect(candidate.get(),
                                 reinterpret_cast<const sockaddr*>(&remote_addr.storage),
                                 remote_addr.length);
        if (rc == 0) {
            impl_->sock = std::move(candidate);
            impl_->bound_port = detail::queryBoundPort(impl_->sock.get());
            impl_->state = LinkState::Connected;
            return true;
        }

        const int conn_err = detail::lastSocketError();
        if (detail::isInProgressError(conn_err)) {
            impl_->sock = std::move(candidate);
            impl_->state = LinkState::Connecting;
            return true;
        }

        impl_->closeWithState(LinkState::Error);
        return false;
    }

    detail::ResolvedAddress bind_addr{};
    if (!detail::resolveEndpointAddress(
            impl_->endpoint.host, impl_->endpoint.port, true, bind_addr, err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    detail::SocketHandle listener(::socket(bind_addr.family, SOCK_STREAM, IPPROTO_TCP));
    if (!listener.valid() ||
        !detail::setReuseAddr(listener.get(), err) ||
        !detail::setNonBlocking(listener.get(), err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (::bind(listener.get(),
               reinterpret_cast<const sockaddr*>(&bind_addr.storage),
               bind_addr.length) != 0) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (::listen(listener.get(), 4) != 0) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    impl_->bound_port = detail::queryBoundPort(listener.get());
    impl_->sock = std::move(listener);
    impl_->state = LinkState::Connected;
    return true;
}

void TcpLink::close() {
    impl_->closeWithState(LinkState::Disconnected);
}

bool TcpLink::isOpen() const noexcept {
    if (!impl_->sock.valid()) {
        return false;
    }
    if (impl_->endpoint.scheme == LinkScheme::Tcp) {
        return impl_->state == LinkState::Connecting || impl_->state == LinkState::Connected;
    }
    return impl_->state == LinkState::Connected;
}

LinkState TcpLink::state() const noexcept {
    return impl_->state;
}

std::string TcpLink::description() const {
    return formatLinkUri(impl_->endpoint);
}

std::uint16_t TcpLink::boundPort() const noexcept {
    return impl_->bound_port;
}

bool TcpLink::hasClient() const noexcept {
    return impl_->endpoint.scheme == LinkScheme::TcpServer && impl_->client_sock.valid();
}

std::ptrdiff_t TcpLink::readSome(std::span<std::uint8_t> out, std::string& error_out) {
    if (!isOpen()) {
        error_out = "TCP link is not open";
        return -1;
    }

    if (impl_->endpoint.scheme == LinkScheme::Tcp) {
        if (impl_->state == LinkState::Connecting) {
            const auto status = impl_->advanceClientConnect(error_out);
            if (status == detail::PollConnectStatus::Pending) {
                return 0;
            }
            if (status == detail::PollConnectStatus::Failed) {
                return -1;
            }
        }
        if (out.empty()) {
            return 0;
        }
        for (;;) {
            const std::ptrdiff_t n = detail::socketRecv(impl_->sock.get(), out);
            if (n > 0) {
                return n;
            }
            if (n == 0) {
                error_out = "TCP peer closed connection";
                impl_->closeWithState(LinkState::Disconnected);
                return -1;
            }
            const int err = detail::lastSocketError();
            if (detail::isWouldBlockError(err)) {
                return 0;
            }
            if (detail::isInterruptedError(err)) {
                continue;
            }
            error_out = "TCP recv failed: " + detail::formatSystemError(err);
            impl_->closeWithState(LinkState::Error);
            return -1;
        }
    }

    if (!impl_->acceptPendingClients(error_out)) {
        return -1;
    }
    if (!impl_->client_sock.valid() || out.empty()) {
        return 0;
    }

    for (;;) {
        const std::ptrdiff_t n = detail::socketRecv(impl_->client_sock.get(), out);
        if (n > 0) {
            return n;
        }
        if (n == 0) {
            // Drop disconnected client while keeping server listener active.
            impl_->client_sock.reset();
            return 0;
        }
        const int err = detail::lastSocketError();
        if (detail::isWouldBlockError(err)) {
            return 0;
        }
        if (detail::isInterruptedError(err)) {
            continue;
        }
        impl_->client_sock.reset();
        return 0;
    }
}

bool TcpLink::writeAll(std::span<const std::uint8_t> data, std::string& error_out) {
    if (!isOpen()) {
        error_out = "TCP link is not open";
        return false;
    }

    if (impl_->endpoint.scheme == LinkScheme::Tcp) {
        if (impl_->state == LinkState::Connecting) {
            const auto status = impl_->advanceClientConnect(error_out);
            if (status == detail::PollConnectStatus::Pending) {
                return true;
            }
            if (status == detail::PollConnectStatus::Failed) {
                return false;
            }
        }
        if (data.empty()) {
            return true;
        }
        const auto send_res = detail::sendTcpSpan(impl_->sock.get(), data, error_out);
        if (send_res != detail::TcpSendResult::Ok) {
            impl_->closeWithState(send_res == detail::TcpSendResult::PeerClosed
                                      ? LinkState::Disconnected
                                      : LinkState::Error);
            return false;
        }
        return true;
    }

    if (!impl_->acceptPendingClients(error_out)) {
        return false;
    }
    if (!impl_->client_sock.valid() || data.empty()) {
        return true;
    }

    std::string send_err;
    const auto send_res = detail::sendTcpSpan(impl_->client_sock.get(), data, send_err);
    if (send_res != detail::TcpSendResult::Ok) {
        impl_->client_sock.reset();
    }
    return true;
}

} // namespace sar::bridge
