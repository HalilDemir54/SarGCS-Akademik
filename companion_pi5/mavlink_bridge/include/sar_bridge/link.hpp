#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace sar::bridge {

enum class LinkState : std::uint8_t {
    Disconnected = 0,
    Connecting,
    Connected,
    Error
};

class IByteLink {
public:
    virtual ~IByteLink() = default;

    [[nodiscard]] virtual bool open() = 0;
    virtual void close() = 0;
    [[nodiscard]] virtual bool isOpen() const noexcept = 0;
    [[nodiscard]] virtual LinkState state() const noexcept = 0;
    [[nodiscard]] virtual std::string description() const = 0;

    [[nodiscard]] virtual std::ptrdiff_t readSome(std::span<std::uint8_t> out,
                                                  std::string& error_out) = 0;
    [[nodiscard]] virtual bool writeAll(std::span<const std::uint8_t> data,
                                        std::string& error_out) = 0;
};

} // namespace sar::bridge
