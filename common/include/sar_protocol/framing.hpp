#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "sar_protocol/error.hpp"

namespace sar::wire {

inline constexpr std::array<std::uint8_t, 4> kMagic = {'S', 'A', 'R', '1'};
inline constexpr std::uint16_t kProtocolVersion = 1;
inline constexpr std::size_t kFrameHeaderSize = 16;
inline constexpr std::uint32_t kMaxHeaderBytes = 65536;
inline constexpr std::uint32_t kMaxPayloadBytes = 4194304;

enum class MessageType : std::uint16_t {
    TimeSyncReq = 0x0001,
    TimeSyncResp = 0x0002,
    DetectionEvent = 0x0010,
    DetectionAck = 0x0011,
    PiHealth = 0x0020,
    VisionCmd = 0x0030,
    VisionCmdAck = 0x0031,
    ErrorFrame = 0x00FF,
};

struct FrameHeader {
    std::uint16_t version{kProtocolVersion};
    MessageType msg_type{MessageType::TimeSyncReq};
    std::uint32_t header_len{0};
    std::uint32_t payload_len{0};
};

struct RawFrame {
    MessageType msg_type{MessageType::TimeSyncReq};
    std::string header_json;
    std::vector<std::uint8_t> payload;
};

[[nodiscard]] bool isKnownMessageType(std::uint16_t raw_type) noexcept;

[[nodiscard]] Result<std::vector<std::uint8_t>> encodeFrame(
    MessageType type,
    std::string_view header_json,
    std::span<const std::uint8_t> payload = {});

class FrameDecoder {
public:
    [[nodiscard]] Result<std::vector<RawFrame>> feed(std::span<const std::uint8_t> chunk);
    void reset() noexcept;
    [[nodiscard]] std::size_t bufferedBytes() const noexcept;

private:
    std::vector<std::uint8_t> buffer_;
};

} // namespace sar::wire
