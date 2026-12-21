#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <system_error>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mswsock.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#endif

namespace sar::bridge::detail {

#ifdef _WIN32
using NativeSocket = SOCKET;
using SockLen = int;
inline constexpr NativeSocket kInvalidSocket = INVALID_SOCKET;
#else
using NativeSocket = int;
using SockLen = socklen_t;
inline constexpr NativeSocket kInvalidSocket = -1;
#endif

[[nodiscard]] inline int lastSocketError() noexcept {
#ifdef _WIN32
    return ::WSAGetLastError();
#else
    return errno;
#endif
}

[[nodiscard]] inline std::string formatSystemError(int err) {
    if (err == 0) {
        return {};
    }
    std::string msg = std::system_category().message(err);
    while (!msg.empty() && (msg.back() == '\r' || msg.back() == '\n' || msg.back() == ' ')) {
        msg.pop_back();
    }
    return "error " + std::to_string(err) + (msg.empty() ? "" : (": " + msg));
}

[[nodiscard]] inline bool isWouldBlockError(int err) noexcept {
#ifdef _WIN32
    return err == WSAEWOULDBLOCK;
#else
    return err == EAGAIN || err == EWOULDBLOCK;
#endif
}

[[nodiscard]] inline bool isInProgressError(int err) noexcept {
#ifdef _WIN32
    return err == WSAEWOULDBLOCK || err == WSAEINPROGRESS;
#else
    return err == EINPROGRESS || err == EWOULDBLOCK || err == EAGAIN;
#endif
}

[[nodiscard]] inline bool isConnResetError(int err) noexcept {
#ifdef _WIN32
    return err == WSAECONNRESET;
#else
    (void)err;
    return false;
#endif
}

[[nodiscard]] inline bool isTransientAcceptError(int err) noexcept {
#ifdef _WIN32
    return err == WSAECONNRESET;
#else
    return err == ECONNABORTED;
#endif
}

[[nodiscard]] inline bool isInterruptedError(int err) noexcept {
#ifdef _WIN32
    return err == WSAEINTR;
#else
    return err == EINTR;
#endif
}

[[nodiscard]] inline bool isMsgSizeError(int err) noexcept {
#ifdef _WIN32
    return err == WSAEMSGSIZE;
#else
    return err == EMSGSIZE;
#endif
}

[[nodiscard]] inline bool isPeerDropSocketError(int err) noexcept {
#ifdef _WIN32
    return err == WSAECONNRESET || err == WSAECONNABORTED || err == WSAENOTCONN || err == WSAESHUTDOWN;
#else
    return err == ECONNRESET || err == EPIPE || err == ENOTCONN || err == ECONNABORTED;
#endif
}

inline bool ensureNetworkReady(std::string& error_out) {
#ifdef _WIN32
    struct WinsockGuard {
        bool ok{false};
        int init_err{0};
        WinsockGuard() noexcept {
            WSADATA data{};
            init_err = ::WSAStartup(MAKEWORD(2, 2), &data);
            ok = (init_err == 0);
        }
        ~WinsockGuard() {
            if (ok) {
                ::WSACleanup();
            }
        }
    };
    static const WinsockGuard guard;
    if (!guard.ok) {
        error_out = "WSAStartup failed (" + formatSystemError(guard.init_err) + ")";
        return false;
    }
#else
    (void)error_out;
#endif
    return true;
}

class SocketHandle final {
public:
    SocketHandle() noexcept = default;
    explicit SocketHandle(NativeSocket sock) noexcept : sock_(sock) {}

    ~SocketHandle() { reset(); }

    SocketHandle(const SocketHandle&) = delete;
    SocketHandle& operator=(const SocketHandle&) = delete;

    SocketHandle(SocketHandle&& other) noexcept : sock_(other.release()) {}

    SocketHandle& operator=(SocketHandle&& other) noexcept {
        if (this != &other) {
            reset(other.release());
        }
        return *this;
    }

    void reset(NativeSocket next = kInvalidSocket) noexcept {
        if (sock_ != kInvalidSocket) {
#ifdef _WIN32
            ::closesocket(sock_);
#else
            ::close(sock_);
#endif
        }
        sock_ = next;
    }

    [[nodiscard]] NativeSocket release() noexcept {
        const NativeSocket out = sock_;
        sock_ = kInvalidSocket;
        return out;
    }

    [[nodiscard]] NativeSocket get() const noexcept { return sock_; }
    [[nodiscard]] bool valid() const noexcept { return sock_ != kInvalidSocket; }

private:
    NativeSocket sock_{kInvalidSocket};
};

struct ResolvedAddress {
    sockaddr_storage storage{};
    SockLen length{0};
    int family{AF_INET};
};

[[nodiscard]] inline bool setNonBlocking(NativeSocket sock, std::string& error_out) {
#ifdef _WIN32
    u_long mode = 1;
    if (::ioctlsocket(sock, FIONBIO, &mode) != 0) {
        error_out = "ioctlsocket(FIONBIO) failed: " + formatSystemError(lastSocketError());
        return false;
    }
#else
    const int flags = ::fcntl(sock, F_GETFL, 0);
    if (flags < 0 || ::fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        error_out = "fcntl(O_NONBLOCK) failed: " + formatSystemError(lastSocketError());
        return false;
    }
#endif
    return true;
}

[[nodiscard]] inline bool setReuseAddr(NativeSocket sock, std::string& error_out) {
    const int opt = 1;
    if (::setsockopt(sock,
                     SOL_SOCKET,
                     SO_REUSEADDR,
                     reinterpret_cast<const char*>(&opt),
                     static_cast<SockLen>(sizeof(opt))) != 0) {
        error_out = "setsockopt(SO_REUSEADDR) failed: " + formatSystemError(lastSocketError());
        return false;
    }
    return true;
}

[[nodiscard]] inline bool setTcpNoDelay(NativeSocket sock, std::string& error_out) {
    const int opt = 1;
    if (::setsockopt(sock,
                     IPPROTO_TCP,
                     TCP_NODELAY,
                     reinterpret_cast<const char*>(&opt),
                     static_cast<SockLen>(sizeof(opt))) != 0) {
        error_out = "setsockopt(TCP_NODELAY) failed: " + formatSystemError(lastSocketError());
        return false;
    }
    return true;
}

[[nodiscard]] inline bool disableUdpConnReset(NativeSocket sock, std::string& error_out) {
#ifdef _WIN32
    BOOL new_behavior = FALSE;
    DWORD bytes_returned = 0;
    if (::WSAIoctl(sock,
                   SIO_UDP_CONNRESET,
                   &new_behavior,
                   static_cast<DWORD>(sizeof(new_behavior)),
                   nullptr,
                   0,
                   &bytes_returned,
                   nullptr,
                   nullptr) != 0) {
        error_out = "WSAIoctl(SIO_UDP_CONNRESET) failed: " + formatSystemError(lastSocketError());
        return false;
    }
#else
    (void)sock;
    (void)error_out;
#endif
    return true;
}

[[nodiscard]] inline ResolvedAddress makeWildcardAddress(int family, std::uint16_t port) noexcept {
    ResolvedAddress addr{};
    if (family == AF_INET6) {
        auto* sin6 = reinterpret_cast<sockaddr_in6*>(&addr.storage);
        sin6->sin6_family = AF_INET6;
        sin6->sin6_port = htons(port);
        sin6->sin6_addr = in6addr_any;
        addr.length = static_cast<SockLen>(sizeof(sockaddr_in6));
        addr.family = AF_INET6;
        return addr;
    }

    auto* sin = reinterpret_cast<sockaddr_in*>(&addr.storage);
    sin->sin_family = AF_INET;
    sin->sin_port = htons(port);
    sin->sin_addr.s_addr = htonl(INADDR_ANY);
    addr.length = static_cast<SockLen>(sizeof(sockaddr_in));
    addr.family = AF_INET;
    return addr;
}

[[nodiscard]] inline bool resolveEndpointAddress(const std::string& host,
                                                 std::uint16_t port,
                                                 bool allow_empty_wildcard,
                                                 ResolvedAddress& out,
                                                 std::string& error_out) {
    out = ResolvedAddress{};
    if (host.empty()) {
        if (!allow_empty_wildcard) {
            error_out = "Endpoint host cannot be empty";
            return false;
        }
        out = makeWildcardAddress(AF_INET, port);
        return true;
    }

    {
        sockaddr_in sin{};
        sin.sin_family = AF_INET;
        sin.sin_port = htons(port);
        if (::inet_pton(AF_INET, host.c_str(), &sin.sin_addr) == 1) {
            std::memcpy(&out.storage, &sin, sizeof(sin));
            out.length = static_cast<SockLen>(sizeof(sin));
            out.family = AF_INET;
            return true;
        }
    }

    if (host.find(':') != std::string::npos) {
        sockaddr_in6 sin6{};
        sin6.sin6_family = AF_INET6;
        sin6.sin6_port = htons(port);
        if (::inet_pton(AF_INET6, host.c_str(), &sin6.sin6_addr) == 1) {
            std::memcpy(&out.storage, &sin6, sizeof(sin6));
            out.length = static_cast<SockLen>(sizeof(sin6));
            out.family = AF_INET6;
            return true;
        }
    }

    const std::string port_str = std::to_string(port);
    auto tryResolveFamily = [&](int family) -> int {
        addrinfo hints{};
        hints.ai_family = family;
        hints.ai_socktype = 0;
        addrinfo* res = nullptr;
        const int rc = ::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res);
        if (rc == 0 && res != nullptr) {
            if (res->ai_addr != nullptr &&
                res->ai_addrlen <= sizeof(out.storage)) {
                std::memcpy(&out.storage, res->ai_addr, res->ai_addrlen);
                out.length = static_cast<SockLen>(res->ai_addrlen);
                out.family = res->ai_family;
                ::freeaddrinfo(res);
                return 0;
            }
            ::freeaddrinfo(res);
            return EAI_FAIL;
        }
        if (res != nullptr) {
            ::freeaddrinfo(res);
        }
        return rc;
    };

    int rc = tryResolveFamily(AF_INET);
    if (rc != 0) {
        rc = tryResolveFamily(AF_INET6);
    }
    if (rc != 0) {
#ifdef _WIN32
        error_out = "getaddrinfo('" + host + "') failed: " + formatSystemError(rc);
#else
        error_out = "getaddrinfo('" + host + "') failed: " + std::string(::gai_strerror(rc));
#endif
        return false;
    }
    return true;
}

[[nodiscard]] inline std::uint16_t queryBoundPort(NativeSocket sock) noexcept {
    if (sock == kInvalidSocket) {
        return 0;
    }
    sockaddr_storage ss{};
    SockLen len = static_cast<SockLen>(sizeof(ss));
    if (::getsockname(sock, reinterpret_cast<sockaddr*>(&ss), &len) != 0) {
        return 0;
    }
    if (ss.ss_family == AF_INET) {
        const auto* sin = reinterpret_cast<const sockaddr_in*>(&ss);
        return ntohs(sin->sin_port);
    }
    if (ss.ss_family == AF_INET6) {
        const auto* sin6 = reinterpret_cast<const sockaddr_in6*>(&ss);
        return ntohs(sin6->sin6_port);
    }
    return 0;
}

enum class PollConnectStatus : std::uint8_t {
    Pending = 0,
    Connected,
    Failed
};

[[nodiscard]] inline PollConnectStatus pollNonBlockingConnect(NativeSocket sock,
                                                              std::string& error_out) {
#ifdef _WIN32
    WSAPOLLFD pfd{};
    pfd.fd = sock;
    pfd.events = POLLOUT;
    const int rc = ::WSAPoll(&pfd, 1, 0);
#else
    pollfd pfd{};
    pfd.fd = sock;
    pfd.events = POLLOUT;
    const int rc = ::poll(&pfd, 1, 0);
#endif
    if (rc == 0) {
        return PollConnectStatus::Pending;
    }
    if (rc < 0) {
        const int err = lastSocketError();
        if (isInterruptedError(err)) {
            return PollConnectStatus::Pending;
        }
        error_out = "poll(connect) failed: " + formatSystemError(err);
        return PollConnectStatus::Failed;
    }

    int so_error = 0;
    SockLen len = static_cast<SockLen>(sizeof(so_error));
    if (::getsockopt(sock,
                     SOL_SOCKET,
                     SO_ERROR,
                     reinterpret_cast<char*>(&so_error),
                     &len) != 0) {
        so_error = lastSocketError();
    }
    if (so_error != 0) {
        error_out = "TCP connect failed: " + formatSystemError(so_error);
        return PollConnectStatus::Failed;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        error_out = "TCP connect failed (socket error/hangup)";
        return PollConnectStatus::Failed;
    }
    if ((pfd.revents & POLLOUT) != 0) {
        return PollConnectStatus::Connected;
    }
    return PollConnectStatus::Pending;
}

[[nodiscard]] inline bool waitSocketWritable(NativeSocket sock,
                                             int timeout_ms,
                                             bool& ready_out,
                                             std::string& error_out) {
    ready_out = false;
#ifdef _WIN32
    WSAPOLLFD pfd{};
    pfd.fd = sock;
    pfd.events = POLLOUT;
    const int rc = ::WSAPoll(&pfd, 1, timeout_ms);
#else
    pollfd pfd{};
    pfd.fd = sock;
    pfd.events = POLLOUT;
    const int rc = ::poll(&pfd, 1, timeout_ms);
#endif
    if (rc < 0) {
        const int err = lastSocketError();
        if (isInterruptedError(err)) {
            return true;
        }
        error_out = "poll(write) failed: " + formatSystemError(err);
        return false;
    }
    if (rc == 0) {
        return true;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        error_out = "Socket error/hangup while waiting to write";
        return false;
    }
    ready_out = (pfd.revents & POLLOUT) != 0;
    return true;
}

[[nodiscard]] inline std::ptrdiff_t socketRecvFrom(NativeSocket sock,
                                                   std::span<std::uint8_t> out,
                                                   sockaddr_storage& sender_out,
                                                   SockLen& sender_len_out) noexcept {
    const std::size_t capped = (std::min)(out.size(), std::size_t{65536});
    sender_len_out = static_cast<SockLen>(sizeof(sender_out));
#ifdef _WIN32
    const int n = ::recvfrom(sock,
                             reinterpret_cast<char*>(out.data()),
                             static_cast<int>(capped),
                             0,
                             reinterpret_cast<sockaddr*>(&sender_out),
                             &sender_len_out);
    return static_cast<std::ptrdiff_t>(n);
#else
    const ssize_t n = ::recvfrom(sock,
                                 out.data(),
                                 capped,
                                 0,
                                 reinterpret_cast<sockaddr*>(&sender_out),
                                 &sender_len_out);
    return static_cast<std::ptrdiff_t>(n);
#endif
}

[[nodiscard]] inline std::ptrdiff_t socketSendTo(NativeSocket sock,
                                                 std::span<const std::uint8_t> data,
                                                 const sockaddr_storage& dest,
                                                 SockLen dest_len) noexcept {
    constexpr std::size_t kMaxUdpPayloadBytes = 65507;
    if (data.size() > kMaxUdpPayloadBytes) {
#ifdef _WIN32
        ::WSASetLastError(WSAEMSGSIZE);
#else
        errno = EMSGSIZE;
#endif
        return -1;
    }
#ifdef _WIN32
    const int n = ::sendto(sock,
                           reinterpret_cast<const char*>(data.data()),
                           static_cast<int>(data.size()),
                           0,
                           reinterpret_cast<const sockaddr*>(&dest),
                           dest_len);
    return static_cast<std::ptrdiff_t>(n);
#else
    const ssize_t n = ::sendto(sock,
                               data.data(),
                               data.size(),
                               0,
                               reinterpret_cast<const sockaddr*>(&dest),
                               dest_len);
    return static_cast<std::ptrdiff_t>(n);
#endif
}

[[nodiscard]] inline std::ptrdiff_t socketRecv(NativeSocket sock,
                                               std::span<std::uint8_t> out) noexcept {
    const std::size_t capped = (std::min)(out.size(), std::size_t{65536});
#ifdef _WIN32
    const int n = ::recv(sock,
                         reinterpret_cast<char*>(out.data()),
                         static_cast<int>(capped),
                         0);
    return static_cast<std::ptrdiff_t>(n);
#else
    const ssize_t n = ::recv(sock, out.data(), capped, 0);
    return static_cast<std::ptrdiff_t>(n);
#endif
}

[[nodiscard]] inline std::ptrdiff_t socketSend(NativeSocket sock,
                                               std::span<const std::uint8_t> data) noexcept {
    const std::size_t capped = (std::min)(data.size(), std::size_t{65536});
#ifdef _WIN32
    const int n = ::send(sock,
                         reinterpret_cast<const char*>(data.data()),
                         static_cast<int>(capped),
                         0);
    return static_cast<std::ptrdiff_t>(n);
#else
    int flags = 0;
#ifdef MSG_NOSIGNAL
    flags = MSG_NOSIGNAL;
#endif
    const ssize_t n = ::send(sock, data.data(), capped, flags);
    return static_cast<std::ptrdiff_t>(n);
#endif
}

enum class TcpSendResult : std::uint8_t {
    Ok = 0,
    PeerClosed,
    FatalError
};

[[nodiscard]] inline TcpSendResult sendTcpSpan(NativeSocket sock,
                                               std::span<const std::uint8_t> data,
                                               std::string& error_out) {
    std::size_t offset = 0;
    int would_block_retries = 0;
    while (offset < data.size()) {
        const std::ptrdiff_t n = socketSend(sock, data.subspan(offset));
        if (n > 0) {
            offset += static_cast<std::size_t>(n);
            would_block_retries = 0;
            continue;
        }
        if (n == 0) {
            error_out = "TCP connection closed during send";
            return TcpSendResult::PeerClosed;
        }
        const int err = lastSocketError();
        if (isInterruptedError(err)) {
            continue;
        }
        if (isWouldBlockError(err)) {
            if (++would_block_retries <= 5) {
                bool ready = false;
                if (!waitSocketWritable(sock, 5, ready, error_out)) {
                    return TcpSendResult::PeerClosed;
                }
                continue;
            }
            error_out = "TCP send buffer remained full (EAGAIN/WSAEWOULDBLOCK)";
            return TcpSendResult::FatalError;
        }
        error_out = "TCP send failed: " + formatSystemError(err);
        return isPeerDropSocketError(err) ? TcpSendResult::PeerClosed : TcpSendResult::FatalError;
    }
    return TcpSendResult::Ok;
}

} // namespace sar::bridge::detail
