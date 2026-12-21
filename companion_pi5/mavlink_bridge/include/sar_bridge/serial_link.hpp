#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "sar_bridge/link.hpp"
#include "sar_bridge/link_uri.hpp"

namespace sar::bridge {

class SerialLink final : public IByteLink {
public:
    explicit SerialLink(LinkEndpoint endpoint);
    ~SerialLink() override;

    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;

    [[nodiscard]] static std::vector<std::string> candidateDevicesForAuto();

    [[nodiscard]] bool open() override;
    void close() override;
    [[nodiscard]] bool isOpen() const noexcept override;
    [[nodiscard]] LinkState state() const noexcept override;
    [[nodiscard]] std::string description() const override;
    [[nodiscard]] const std::string& activeDevice() const noexcept;

    [[nodiscard]] std::ptrdiff_t readSome(std::span<std::uint8_t> out,
                                          std::string& error_out) override;
    [[nodiscard]] bool writeAll(std::span<const std::uint8_t> data,
                                std::string& error_out) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace sar::bridge
