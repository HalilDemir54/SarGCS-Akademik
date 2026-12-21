#include "sar_bridge/serial_link.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace sar::bridge {
namespace {

[[nodiscard]] std::string formatOsError(int err) {
    if (err == 0) {
        return {};
    }
    std::string msg = std::system_category().message(err);
    while (!msg.empty() && (msg.back() == '\r' || msg.back() == '\n' || msg.back() == ' ')) {
        msg.pop_back();
    }
    return "error " + std::to_string(err) + (msg.empty() ? "" : (": " + msg));
}

#ifdef _WIN32

class SerialHandle final {
public:
    SerialHandle() noexcept = default;
    explicit SerialHandle(HANDLE handle) noexcept : handle_(handle) {}
    ~SerialHandle() { reset(); }

    SerialHandle(const SerialHandle&) = delete;
    SerialHandle& operator=(const SerialHandle&) = delete;

    SerialHandle(SerialHandle&& other) noexcept : handle_(other.release()) {}

    SerialHandle& operator=(SerialHandle&& other) noexcept {
        if (this != &other) {
            reset(other.release());
        }
        return *this;
    }

    void reset(HANDLE next = INVALID_HANDLE_VALUE) noexcept {
        if (handle_ != INVALID_HANDLE_VALUE) {
            ::CloseHandle(handle_);
        }
        handle_ = next;
    }

    [[nodiscard]] HANDLE release() noexcept {
        const HANDLE out = handle_;
        handle_ = INVALID_HANDLE_VALUE;
        return out;
    }

    [[nodiscard]] HANDLE get() const noexcept { return handle_; }
    [[nodiscard]] bool valid() const noexcept { return handle_ != INVALID_HANDLE_VALUE; }

private:
    HANDLE handle_{INVALID_HANDLE_VALUE};
};

[[nodiscard]] std::string toWin32SerialPath(const std::string& device) {
    if (device.starts_with("\\\\.\\") || device.starts_with("\\\\?\\") ||
        device.starts_with('/')) {
        return device;
    }
    return "\\\\.\\" + device;
}

[[nodiscard]] bool parseComPortNumber(const std::string& name, int& port_num_out) noexcept {
    if (name.size() < 4 || name[0] != 'C' || name[1] != 'O' || name[2] != 'M') {
        return false;
    }
    for (std::size_t i = 3; i < name.size(); ++i) {
        if (std::isdigit(static_cast<unsigned char>(name[i])) == 0) {
            return false;
        }
    }
    int parsed = 0;
    const auto* begin = name.data() + 3;
    const auto* end = name.data() + name.size();
    const auto [ptr, ec] = std::from_chars(begin, end, parsed);
    if (ec != std::errc{} || ptr != end || parsed <= 0) {
        return false;
    }
    port_num_out = parsed;
    return true;
}

#else

class FdHandle final {
public:
    FdHandle() noexcept = default;
    explicit FdHandle(int fd) noexcept : fd_(fd) {}
    ~FdHandle() { reset(); }

    FdHandle(const FdHandle&) = delete;
    FdHandle& operator=(const FdHandle&) = delete;

    FdHandle(FdHandle&& other) noexcept : fd_(other.release()) {}

    FdHandle& operator=(FdHandle&& other) noexcept {
        if (this != &other) {
            reset(other.release());
        }
        return *this;
    }

    void reset(int next = -1) noexcept {
        if (fd_ >= 0) {
            ::close(fd_);
        }
        fd_ = next;
    }

    [[nodiscard]] int release() noexcept {
        const int out = fd_;
        fd_ = -1;
        return out;
    }

    [[nodiscard]] int get() const noexcept { return fd_; }
    [[nodiscard]] bool valid() const noexcept { return fd_ >= 0; }

private:
    int fd_{-1};
};

[[nodiscard]] speed_t mapPosixBaudRate(std::uint32_t baud_rate) noexcept {
    switch (baud_rate) {
    case 1200:
        return B1200;
    case 1800:
        return B1800;
    case 2400:
        return B2400;
    case 4800:
        return B4800;
    case 9600:
        return B9600;
    case 19200:
        return B19200;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
#ifdef B230400
    case 230400:
        return B230400;
#endif
#ifdef B460800
    case 460800:
        return B460800;
#endif
#ifdef B500000
    case 500000:
        return B500000;
#endif
#ifdef B576000
    case 576000:
        return B576000;
#endif
#ifdef B921600
    case 921600:
        return B921600;
#endif
#ifdef B1000000
    case 1000000:
        return B1000000;
#endif
#ifdef B1152000
    case 1152000:
        return B1152000;
#endif
#ifdef B1500000
    case 1500000:
        return B1500000;
#endif
#ifdef B2000000
    case 2000000:
        return B2000000;
#endif
#ifdef B4000000
    case 4000000:
        return B4000000;
#endif
    default:
        return B0;
    }
}

#endif

} // namespace

struct SerialLink::Impl {
    explicit Impl(LinkEndpoint ep) : endpoint(std::move(ep)) {}

    LinkEndpoint endpoint;
    LinkState state{LinkState::Disconnected};
    std::string active_device;
#ifdef _WIN32
    SerialHandle handle;
#else
    FdHandle handle;
#endif

    void closeWithState(LinkState next_state) noexcept {
        handle.reset();
        active_device.clear();
        state = next_state;
    }

    [[nodiscard]] bool openSingleDevice(const std::string& device, std::string& error_out) {
        if (device.empty()) {
            error_out = "Serial device path cannot be empty";
            return false;
        }
        if (endpoint.baud_rate == 0U) {
            error_out = "Serial baud rate must be non-zero";
            return false;
        }

#ifdef _WIN32
        const std::string win_path = toWin32SerialPath(device);
        HANDLE raw = ::CreateFileA(win_path.c_str(),
                                   GENERIC_READ | GENERIC_WRITE,
                                   0,
                                   nullptr,
                                   OPEN_EXISTING,
                                   FILE_ATTRIBUTE_NORMAL,
                                   nullptr);
        if (raw == INVALID_HANDLE_VALUE) {
            error_out = "CreateFileA('" + device + "') failed: " +
                        formatOsError(static_cast<int>(::GetLastError()));
            return false;
        }

        SerialHandle candidate(raw);
        DCB dcb{};
        dcb.DCBlength = sizeof(DCB);
        if (::GetCommState(candidate.get(), &dcb) == FALSE) {
            error_out = "GetCommState('" + device + "') failed: " +
                        formatOsError(static_cast<int>(::GetLastError()));
            return false;
        }

        dcb.BaudRate = static_cast<DWORD>(endpoint.baud_rate);
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fParity = FALSE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        dcb.fDsrSensitivity = FALSE;
        dcb.fTXContinueOnXoff = FALSE;
        dcb.fOutX = FALSE;
        dcb.fInX = FALSE;
        dcb.fErrorChar = FALSE;
        dcb.fNull = FALSE;
        dcb.fAbortOnError = FALSE;

        if (::SetCommState(candidate.get(), &dcb) == FALSE) {
            error_out = "SetCommState('" + device + "') failed: " +
                        formatOsError(static_cast<int>(::GetLastError()));
            return false;
        }

        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.ReadTotalTimeoutMultiplier = 0;
        timeouts.ReadTotalTimeoutConstant = 0;
        timeouts.WriteTotalTimeoutMultiplier = 0;
        timeouts.WriteTotalTimeoutConstant = 0;
        if (::SetCommTimeouts(candidate.get(), &timeouts) == FALSE) {
            error_out = "SetCommTimeouts('" + device + "') failed: " +
                        formatOsError(static_cast<int>(::GetLastError()));
            return false;
        }

        (void)::SetupComm(candidate.get(), 16384, 16384);
        (void)::PurgeComm(candidate.get(),
                          PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);

        handle = std::move(candidate);
        return true;
#else
        const speed_t speed = mapPosixBaudRate(endpoint.baud_rate);
        if (speed == B0) {
            error_out = "Unsupported POSIX serial baud rate: " + std::to_string(endpoint.baud_rate);
            return false;
        }

        const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            error_out = "open('" + device + "') failed: " + formatOsError(errno);
            return false;
        }

        FdHandle candidate(fd);
        const int fd_flags = ::fcntl(candidate.get(), F_GETFD, 0);
        if (fd_flags >= 0) {
            (void)::fcntl(candidate.get(), F_SETFD, fd_flags | FD_CLOEXEC);
        }

        termios tty{};
        if (::tcgetattr(candidate.get(), &tty) != 0) {
            error_out = "tcgetattr('" + device + "') failed: " + formatOsError(errno);
            return false;
        }

        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE | PARENB | PARODD | CSTOPB);
        tty.c_cflag |= CS8;
#ifdef CRTSCTS
        tty.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
#endif
        tty.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO | ECHOE | ECHONL | ISIG | IEXTEN);
        tty.c_iflag &= ~static_cast<tcflag_t>(
            IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
        tty.c_oflag &= ~static_cast<tcflag_t>(OPOST | ONLCR);
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;

        if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
            error_out = "cfsetispeed/ospeed('" + device + "') failed: " + formatOsError(errno);
            return false;
        }
        if (::tcsetattr(candidate.get(), TCSANOW, &tty) != 0) {
            error_out = "tcsetattr('" + device + "') failed: " + formatOsError(errno);
            return false;
        }
        (void)::tcflush(candidate.get(), TCIOFLUSH);

        handle = std::move(candidate);
        return true;
#endif
    }
};

SerialLink::SerialLink(LinkEndpoint endpoint)
    : impl_(std::make_unique<Impl>(std::move(endpoint))) {}

SerialLink::~SerialLink() = default;

std::vector<std::string> SerialLink::candidateDevicesForAuto() {
    std::vector<std::string> out;
#ifdef _WIN32
    std::size_t buf_size = 65536;
    std::vector<char> buffer;
    DWORD copied = 0;
    for (int attempt = 0; attempt < 5; ++attempt) {
        buffer.assign(buf_size, '\0');
        copied = ::QueryDosDeviceA(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
        if (copied > 0) {
            break;
        }
        if (::GetLastError() != ERROR_INSUFFICIENT_BUFFER) {
            return out;
        }
        buf_size *= 2U;
    }
    if (copied == 0) {
        return out;
    }

    std::vector<std::pair<int, std::string>> com_ports;
    const char* p = buffer.data();
    const char* const end = buffer.data() + copied;
    while (p < end && *p != '\0') {
        const std::string entry(p);
        int port_num = 0;
        if (parseComPortNumber(entry, port_num)) {
            com_ports.emplace_back(port_num, entry);
        }
        p += entry.size() + 1U;
    }
    std::sort(com_ports.begin(),
              com_ports.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& [num, name] : com_ports) {
        (void)num;
        if (std::find(out.begin(), out.end(), name) == out.end()) {
            out.push_back(name);
        }
    }
#else
    std::error_code ec;
    const std::filesystem::path by_id_dir("/dev/serial/by-id");
    if (std::filesystem::exists(by_id_dir, ec) && std::filesystem::is_directory(by_id_dir, ec)) {
        std::vector<std::string> by_id_entries;
        for (const auto& entry : std::filesystem::directory_iterator(by_id_dir, ec)) {
            if (!ec) {
                const std::string path_str = entry.path().string();
                if (!path_str.empty()) {
                    by_id_entries.push_back(path_str);
                }
            }
        }
        std::sort(by_id_entries.begin(), by_id_entries.end());
        for (auto& path_str : by_id_entries) {
            out.push_back(std::move(path_str));
        }
    }

    static constexpr std::array<const char*, 4> kFallbackDevs{
        "/dev/ttyACM0",
        "/dev/ttyUSB0",
        "/dev/ttyAMA0",
        "/dev/serial0",
    };
    for (const char* dev : kFallbackDevs) {
        if (std::filesystem::exists(dev, ec) &&
            std::find(out.begin(), out.end(), dev) == out.end()) {
            out.emplace_back(dev);
        }
    }
#endif
    return out;
}

bool SerialLink::open() {
    impl_->closeWithState(LinkState::Disconnected);
    if (impl_->endpoint.scheme != LinkScheme::Serial) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    std::string err;
    if (impl_->endpoint.serial_auto) {
        const auto candidates = candidateDevicesForAuto();
        for (const auto& dev : candidates) {
            if (impl_->openSingleDevice(dev, err)) {
                impl_->active_device = dev;
                impl_->state = LinkState::Connected;
                return true;
            }
        }
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    if (!impl_->openSingleDevice(impl_->endpoint.serial_device, err)) {
        impl_->closeWithState(LinkState::Error);
        return false;
    }

    impl_->active_device = impl_->endpoint.serial_device;
    impl_->state = LinkState::Connected;
    return true;
}

void SerialLink::close() {
    impl_->closeWithState(LinkState::Disconnected);
}

bool SerialLink::isOpen() const noexcept {
    return impl_->handle.valid() && impl_->state == LinkState::Connected;
}

LinkState SerialLink::state() const noexcept {
    return impl_->state;
}

std::string SerialLink::description() const {
    std::string desc = formatLinkUri(impl_->endpoint);
    if (impl_->endpoint.serial_auto && !impl_->active_device.empty()) {
        desc += " [" + impl_->active_device + "]";
    }
    return desc;
}

const std::string& SerialLink::activeDevice() const noexcept {
    return impl_->active_device;
}

std::ptrdiff_t SerialLink::readSome(std::span<std::uint8_t> out, std::string& error_out) {
    if (!isOpen()) {
        error_out = "Serial link is not open";
        return -1;
    }
    if (out.empty()) {
        return 0;
    }

#ifdef _WIN32
    DWORD bytes_read = 0;
    const DWORD to_read = static_cast<DWORD>((std::min)(out.size(), std::size_t{65536}));
    if (::ReadFile(impl_->handle.get(), out.data(), to_read, &bytes_read, nullptr) == FALSE) {
        error_out = "Serial ReadFile failed: " + formatOsError(static_cast<int>(::GetLastError()));
        impl_->closeWithState(LinkState::Error);
        return -1;
    }
    return static_cast<std::ptrdiff_t>(bytes_read);
#else
    for (;;) {
        const ssize_t n = ::read(impl_->handle.get(), out.data(), out.size());
        if (n > 0) {
            return static_cast<std::ptrdiff_t>(n);
        }
        if (n == 0) {
            error_out = "Serial device disconnected (EOF)";
            impl_->closeWithState(LinkState::Error);
            return -1;
        }
        const int err = errno;
        if (err == EINTR) {
            continue;
        }
        if (err == EAGAIN || err == EWOULDBLOCK) {
            return 0;
        }
        error_out = "Serial read failed: " + formatOsError(err);
        impl_->closeWithState(LinkState::Error);
        return -1;
    }
#endif
}

bool SerialLink::writeAll(std::span<const std::uint8_t> data, std::string& error_out) {
    if (!isOpen()) {
        error_out = "Serial link is not open";
        return false;
    }
    if (data.empty()) {
        return true;
    }

#ifdef _WIN32
    std::size_t offset = 0;
    while (offset < data.size()) {
        const DWORD chunk = static_cast<DWORD>(
            (std::min)(data.size() - offset, std::size_t{65536}));
        DWORD written = 0;
        if (::WriteFile(impl_->handle.get(),
                        data.data() + offset,
                        chunk,
                        &written,
                        nullptr) == FALSE) {
            error_out = "Serial WriteFile failed: " +
                        formatOsError(static_cast<int>(::GetLastError()));
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        if (written == 0U) {
            error_out = "Serial WriteFile wrote 0 bytes";
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        offset += static_cast<std::size_t>(written);
    }
    return true;
#else
    std::size_t offset = 0;
    int would_block_retries = 0;
    while (offset < data.size()) {
        const ssize_t n = ::write(impl_->handle.get(),
                                  data.data() + offset,
                                  data.size() - offset);
        if (n > 0) {
            offset += static_cast<std::size_t>(n);
            would_block_retries = 0;
            continue;
        }
        if (n == 0) {
            error_out = "Serial write wrote 0 bytes";
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        const int err = errno;
        if (err == EINTR) {
            continue;
        }
        if (err == EAGAIN || err == EWOULDBLOCK) {
            if (++would_block_retries <= 4) {
                pollfd pfd{};
                pfd.fd = impl_->handle.get();
                pfd.events = POLLOUT;
                (void)::poll(&pfd, 1, 5);
                continue;
            }
            error_out = "Serial write buffer remained full (EAGAIN)";
            impl_->closeWithState(LinkState::Error);
            return false;
        }
        error_out = "Serial write failed: " + formatOsError(err);
        impl_->closeWithState(LinkState::Error);
        return false;
    }
    return true;
#endif
}

} // namespace sar::bridge
