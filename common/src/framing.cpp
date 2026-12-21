#include "sar_protocol/framing.hpp"

#include <algorithm>
#include <cstring>

namespace sar::wire {
namespace {

void writeU16Be(std::uint8_t* dst, std::uint16_t val) noexcept {
    dst[0] = static_cast<std::uint8_t>((val >> 8U) & 0xFFU);
    dst[1] = static_cast<std::uint8_t>(val & 0xFFU);
}

void writeU32Be(std::uint8_t* dst, std::uint32_t val) noexcept {
    dst[0] = static_cast<std::uint8_t>((val >> 24U) & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((val >> 16U) & 0xFFU);
    dst[2] = static_cast<std::uint8_t>((val >> 8U) & 0xFFU);
    dst[3] = static_cast<std::uint8_t>(val & 0xFFU);
}

[[nodiscard]] std::uint16_t readU16Be(const std::uint8_t* src) noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(src[0]) << 8U) |
        static_cast<std::uint16_t>(src[1]));
}

[[nodiscard]] std::uint32_t readU32Be(const std::uint8_t* src) noexcept {
    return (static_cast<std::uint32_t>(src[0]) << 24U) |
           (static_cast<std::uint32_t>(src[1]) << 16U) |
           (static_cast<std::uint32_t>(src[2]) << 8U) |
           static_cast<std::uint32_t>(src[3]);
}

[[nodiscard]] Result<FrameHeader> parseAndValidateHeader(std::span<const std::uint8_t> hdr) {
    if (hdr.size() < kFrameHeaderSize) {
        return Result<FrameHeader>::makeErr(ErrorCode::InvalidMagic, "Header truncated");
    }
    if (!std::equal(kMagic.begin(), kMagic.end(), hdr.begin())) {
        return Result<FrameHeader>::makeErr(ErrorCode::InvalidMagic, "Invalid frame magic bytes");
    }

    const std::uint16_t version = readU16Be(hdr.data() + 4);
    if (version != kProtocolVersion) {
        return Result<FrameHeader>::makeErr(ErrorCode::UnsupportedVersion,
                                            "Unsupported frame protocol version");
    }

    const std::uint16_t raw_type = readU16Be(hdr.data() + 6);
    if (!isKnownMessageType(raw_type)) {
        return Result<FrameHeader>::makeErr(ErrorCode::UnknownMessageType,
                                            "Unknown frame message type");
    }

    const std::uint32_t header_len = readU32Be(hdr.data() + 8);
    if (header_len == 0 || header_len > kMaxHeaderBytes) {
        return Result<FrameHeader>::makeErr(ErrorCode::HeaderTooLarge,
                                            "Header length must be in [1, 65536]");
    }

    const std::uint32_t payload_len = readU32Be(hdr.data() + 12);
    if (payload_len > kMaxPayloadBytes) {
        return Result<FrameHeader>::makeErr(ErrorCode::PayloadTooLarge,
                                            "Payload length exceeds 4 MiB limit");
    }

    return Result<FrameHeader>::makeOk(FrameHeader{
        .version = version,
        .msg_type = static_cast<MessageType>(raw_type),
        .header_len = header_len,
        .payload_len = payload_len,
    });
}

} // namespace

bool isKnownMessageType(std::uint16_t raw_type) noexcept {
    switch (static_cast<MessageType>(raw_type)) {
        case MessageType::TimeSyncReq:
        case MessageType::TimeSyncResp:
        case MessageType::DetectionEvent:
        case MessageType::DetectionAck:
        case MessageType::PiHealth:
        case MessageType::VisionCmd:
        case MessageType::VisionCmdAck:
        case MessageType::ErrorFrame:
            return true;
    }
    return false;
}

Result<std::vector<std::uint8_t>> encodeFrame(MessageType type,
                                              std::string_view header_json,
                                              std::span<const std::uint8_t> payload) {
    if (!isKnownMessageType(static_cast<std::uint16_t>(type))) {
        return Result<std::vector<std::uint8_t>>::makeErr(ErrorCode::UnknownMessageType,
                                                          "Unknown message type");
    }
    if (header_json.empty() || header_json.size() > kMaxHeaderBytes) {
        return Result<std::vector<std::uint8_t>>::makeErr(ErrorCode::HeaderTooLarge,
                                                          "Header JSON length must be in [1, 65536]");
    }
    if (payload.size() > kMaxPayloadBytes) {
        return Result<std::vector<std::uint8_t>>::makeErr(ErrorCode::PayloadTooLarge,
                                                          "Payload exceeds 4 MiB limit");
    }

    const std::size_t total_size = kFrameHeaderSize + header_json.size() + payload.size();
    std::vector<std::uint8_t> out(total_size);

    std::copy(kMagic.begin(), kMagic.end(), out.begin());
    writeU16Be(out.data() + 4, kProtocolVersion);
    writeU16Be(out.data() + 6, static_cast<std::uint16_t>(type));
    writeU32Be(out.data() + 8, static_cast<std::uint32_t>(header_json.size()));
    writeU32Be(out.data() + 12, static_cast<std::uint32_t>(payload.size()));

    std::memcpy(out.data() + kFrameHeaderSize, header_json.data(), header_json.size());
    if (!payload.empty()) {
        std::memcpy(out.data() + kFrameHeaderSize + header_json.size(),
                    payload.data(),
                    payload.size());
    }

    return Result<std::vector<std::uint8_t>>::makeOk(std::move(out));
}

Result<std::vector<RawFrame>> FrameDecoder::feed(std::span<const std::uint8_t> chunk) {
    std::vector<RawFrame> frames;
    std::size_t offset = 0;

    while (offset < chunk.size()) {
        if (buffer_.size() < kFrameHeaderSize) {
            const std::size_t need = std::min(kFrameHeaderSize - buffer_.size(),
                                              chunk.size() - offset);
            buffer_.insert(buffer_.end(),
                           chunk.begin() + static_cast<std::ptrdiff_t>(offset),
                           chunk.begin() + static_cast<std::ptrdiff_t>(offset + need));
            offset += need;

            if (buffer_.size() >= kMagic.size() &&
                !std::equal(kMagic.begin(), kMagic.end(), buffer_.begin())) {
                return Result<std::vector<RawFrame>>::makeErr(ErrorCode::InvalidMagic,
                                                              "Invalid frame magic bytes");
            }

            if (buffer_.size() < kFrameHeaderSize) {
                break;
            }
        }

        const auto hdr_res = parseAndValidateHeader(buffer_);
        if (!hdr_res.ok()) {
            return Result<std::vector<RawFrame>>::makeErr(hdr_res.error.code, hdr_res.error.message);
        }

        const FrameHeader& hdr = *hdr_res.value;
        const std::size_t total_frame_bytes =
            kFrameHeaderSize + static_cast<std::size_t>(hdr.header_len) +
            static_cast<std::size_t>(hdr.payload_len);

        if (buffer_.size() < total_frame_bytes) {
            const std::size_t need = std::min(total_frame_bytes - buffer_.size(),
                                              chunk.size() - offset);
            buffer_.insert(buffer_.end(),
                           chunk.begin() + static_cast<std::ptrdiff_t>(offset),
                           chunk.begin() + static_cast<std::ptrdiff_t>(offset + need));
            offset += need;

            if (buffer_.size() < total_frame_bytes) {
                break;
            }
        }

        RawFrame frame;
        frame.msg_type = hdr.msg_type;
        const char* hdr_ptr = reinterpret_cast<const char*>(buffer_.data() + kFrameHeaderSize);
        frame.header_json.assign(hdr_ptr, hdr.header_len);
        if (hdr.payload_len > 0) {
            const auto payload_begin =
                buffer_.begin() + static_cast<std::ptrdiff_t>(kFrameHeaderSize + hdr.header_len);
            frame.payload.assign(payload_begin,
                                 payload_begin + static_cast<std::ptrdiff_t>(hdr.payload_len));
        }

        frames.push_back(std::move(frame));
        buffer_.clear();
    }

    return Result<std::vector<RawFrame>>::makeOk(std::move(frames));
}

void FrameDecoder::reset() noexcept {
    buffer_.clear();
}

std::size_t FrameDecoder::bufferedBytes() const noexcept {
    return buffer_.size();
}

} // namespace sar::wire
