#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "sar_protocol/framing.hpp"

namespace {

TEST(FramingTest, RoundTripsFrameWithHeaderAndBinaryPayload) {
    const std::string hdr = R"({"seq":42})";
    const std::vector<std::uint8_t> payload = {0xFF, 0xD8, 0xFF, 0xE0, 0x11, 0x22};

    const auto encoded = sar::wire::encodeFrame(sar::wire::MessageType::DetectionEvent, hdr, payload);
    ASSERT_TRUE(encoded.ok()) << encoded.error.message;
    EXPECT_EQ(encoded.value->size(), sar::wire::kFrameHeaderSize + hdr.size() + payload.size());

    sar::wire::FrameDecoder decoder;
    const auto decoded = decoder.feed(*encoded.value);
    ASSERT_TRUE(decoded.ok()) << decoded.error.message;
    ASSERT_EQ(decoded.value->size(), 1U);
    EXPECT_EQ((*decoded.value)[0].msg_type, sar::wire::MessageType::DetectionEvent);
    EXPECT_EQ((*decoded.value)[0].header_json, hdr);
    EXPECT_EQ((*decoded.value)[0].payload, payload);
    EXPECT_EQ(decoder.bufferedBytes(), 0U);
}

TEST(FramingTest, DecodesByteByByteFragmentedTcpStream) {
    const std::string hdr = R"({"event_uuid":"abc"})";
    const std::vector<std::uint8_t> payload = {1, 2, 3, 4, 5};
    const auto encoded = sar::wire::encodeFrame(sar::wire::MessageType::DetectionEvent, hdr, payload);
    ASSERT_TRUE(encoded.ok());

    sar::wire::FrameDecoder decoder;
    std::vector<sar::wire::RawFrame> collected;

    for (std::size_t i = 0; i < encoded.value->size(); ++i) {
        const std::uint8_t byte = (*encoded.value)[i];
        const auto res = decoder.feed(std::span<const std::uint8_t>(&byte, 1));
        ASSERT_TRUE(res.ok()) << "Failed at byte " << i << ": " << res.error.message;
        for (auto& f : *res.value) {
            collected.push_back(std::move(f));
        }
    }

    ASSERT_EQ(collected.size(), 1U);
    EXPECT_EQ(collected[0].header_json, hdr);
    EXPECT_EQ(collected[0].payload, payload);
    EXPECT_EQ(decoder.bufferedBytes(), 0U);
}

TEST(FramingTest, DecodesThreeCoalescedFramesInSingleChunk) {
    const auto f1 = sar::wire::encodeFrame(sar::wire::MessageType::TimeSyncReq, R"({"seq":1})");
    const auto f2 = sar::wire::encodeFrame(sar::wire::MessageType::PiHealth, R"({"fps":22.5})");
    const std::vector<std::uint8_t> jpeg = {0xFF, 0xD8, 0xFF, 0xD9};
    const auto f3 = sar::wire::encodeFrame(sar::wire::MessageType::DetectionEvent, R"({"track_id":3})", jpeg);
    ASSERT_TRUE(f1.ok() && f2.ok() && f3.ok());

    std::vector<std::uint8_t> combined;
    combined.insert(combined.end(), f1.value->begin(), f1.value->end());
    combined.insert(combined.end(), f2.value->begin(), f2.value->end());
    combined.insert(combined.end(), f3.value->begin(), f3.value->end());

    sar::wire::FrameDecoder decoder;
    const auto res = decoder.feed(combined);
    ASSERT_TRUE(res.ok()) << res.error.message;
    ASSERT_EQ(res.value->size(), 3U);
    EXPECT_EQ((*res.value)[0].msg_type, sar::wire::MessageType::TimeSyncReq);
    EXPECT_EQ((*res.value)[1].msg_type, sar::wire::MessageType::PiHealth);
    EXPECT_EQ((*res.value)[2].msg_type, sar::wire::MessageType::DetectionEvent);
    EXPECT_EQ((*res.value)[2].payload, jpeg);
    EXPECT_EQ(decoder.bufferedBytes(), 0U);
}

TEST(FramingTest, RejectsBadMagicUnsupportedVersionUnknownTypeAndZeroHeaderLen) {
    // 1. Bad magic
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> bad_magic = {
            'B', 'A', 'D', '1', 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00};
        const auto res = decoder.feed(bad_magic);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::InvalidMagic);
    }
    // 2. Unsupported version = 2
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> bad_ver = {
            'S', 'A', 'R', '1', 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00};
        const auto res = decoder.feed(bad_ver);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::UnsupportedVersion);
    }
    // 3. Unknown msg_type = 0x1234
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> bad_type = {
            'S', 'A', 'R', '1', 0x00, 0x01, 0x12, 0x34, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00};
        const auto res = decoder.feed(bad_type);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::UnknownMessageType);
    }
    // 4. header_len = 0
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> zero_hdr = {
            'S', 'A', 'R', '1', 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        const auto res = decoder.feed(zero_hdr);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::HeaderTooLarge);
    }
}

TEST(FramingTest, RejectsOversizedHeaderAndPayloadImmediatelyWithoutBufferingBody) {
    // header_len = 65537 (0x00010001)
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> huge_hdr = {
            'S', 'A', 'R', '1', 0x00, 0x01, 0x00, 0x10, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00};
        const auto res = decoder.feed(huge_hdr);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::HeaderTooLarge);
    }
    // payload_len = 4194305 (0x00400001) -> rejected on 16-byte header alone
    {
        sar::wire::FrameDecoder decoder;
        const std::array<std::uint8_t, 16> huge_pay = {
            'S', 'A', 'R', '1', 0x00, 0x01, 0x00, 0x10, 0x00, 0x00, 0x00, 0x02, 0x00, 0x40, 0x00, 0x01};
        const auto res = decoder.feed(huge_pay);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::PayloadTooLarge);
    }
    // encodeFrame also enforces header and payload limits
    const std::string oversized_hdr(sar::wire::kMaxHeaderBytes + 1, 'a');
    EXPECT_EQ(sar::wire::encodeFrame(sar::wire::MessageType::TimeSyncReq, oversized_hdr).error.code,
              sar::ErrorCode::HeaderTooLarge);
    EXPECT_EQ(sar::wire::encodeFrame(sar::wire::MessageType::TimeSyncReq, "").error.code,
              sar::ErrorCode::HeaderTooLarge);
}

TEST(FramingTest, ResetClearsCorruptStateAndDecodesSubsequentValidFrame) {
    sar::wire::FrameDecoder decoder;
    const std::array<std::uint8_t, 4> junk = {'X', 'Y', 'Z', 'W'};
    const auto err = decoder.feed(junk);
    EXPECT_FALSE(err.ok());
    EXPECT_EQ(err.error.code, sar::ErrorCode::InvalidMagic);

    decoder.reset();
    EXPECT_EQ(decoder.bufferedBytes(), 0U);

    const auto valid = sar::wire::encodeFrame(sar::wire::MessageType::VisionCmdAck, R"({"cmd_id":"1","accepted":true,"message":"ok"})");
    ASSERT_TRUE(valid.ok());
    const auto decoded = decoder.feed(*valid.value);
    ASSERT_TRUE(decoded.ok());
    ASSERT_EQ(decoded.value->size(), 1U);
    EXPECT_EQ((*decoded.value)[0].msg_type, sar::wire::MessageType::VisionCmdAck);
}

TEST(FramingTest, MatchesPythonStructPackWireFormat) {
    // Matches Python: struct.pack("!4sHHII", b"SAR1", 1, 0x0010, 2, 3) + b"{}" + bytes([0xAA, 0xBB, 0xCC])
    const std::vector<std::uint8_t> python_bytes = {
        0x53, 0x41, 0x52, 0x31, // "SAR1"
        0x00, 0x01,             // version = 1
        0x00, 0x10,             // msg_type = 0x0010 (DETECTION_EVENT)
        0x00, 0x00, 0x00, 0x02, // header_len = 2
        0x00, 0x00, 0x00, 0x03, // payload_len = 3
        0x7B, 0x7D,             // "{}"
        0xAA, 0xBB, 0xCC,       // payload
    };

    const std::vector<std::uint8_t> payload = {0xAA, 0xBB, 0xCC};
    const auto cpp_encoded = sar::wire::encodeFrame(sar::wire::MessageType::DetectionEvent, "{}", payload);
    ASSERT_TRUE(cpp_encoded.ok());
    EXPECT_EQ(*cpp_encoded.value, python_bytes);

    sar::wire::FrameDecoder decoder;
    const auto decoded = decoder.feed(python_bytes);
    ASSERT_TRUE(decoded.ok());
    ASSERT_EQ(decoded.value->size(), 1U);
    EXPECT_EQ((*decoded.value)[0].msg_type, sar::wire::MessageType::DetectionEvent);
    EXPECT_EQ((*decoded.value)[0].header_json, "{}");
    EXPECT_EQ((*decoded.value)[0].payload, payload);
}

} // namespace
