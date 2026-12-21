#pragma once

#include <cstddef>
#include <string>
#include <string_view>

#include "sar_protocol/error.hpp"
#include "sar_protocol/types.hpp"

namespace sar::msg {

[[nodiscard]] Result<std::string> serializeTimeSyncReq(const TimeSyncReq& msg);
[[nodiscard]] Result<TimeSyncReq> deserializeTimeSyncReq(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeTimeSyncResp(const TimeSyncResp& msg);
[[nodiscard]] Result<TimeSyncResp> deserializeTimeSyncResp(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeDetectionEvent(const DetectionEvent& msg);
[[nodiscard]] Result<DetectionEvent> deserializeDetectionEvent(std::string_view json_str,
                                                             std::size_t actual_payload_size);

[[nodiscard]] Result<std::string> serializeDetectionAck(const DetectionAck& msg);
[[nodiscard]] Result<DetectionAck> deserializeDetectionAck(std::string_view json_str);

[[nodiscard]] Result<std::string> serializePiHealth(const PiHealth& msg);
[[nodiscard]] Result<PiHealth> deserializePiHealth(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeVisionCmd(const VisionCmd& msg);
[[nodiscard]] Result<VisionCmd> deserializeVisionCmd(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeVisionCmdAck(const VisionCmdAck& msg);
[[nodiscard]] Result<VisionCmdAck> deserializeVisionCmdAck(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeErrorFrame(const ErrorFrame& msg);
[[nodiscard]] Result<ErrorFrame> deserializeErrorFrame(std::string_view json_str);

[[nodiscard]] Result<std::string> serializeVlmAssessment(const VlmAssessment& msg);
[[nodiscard]] Result<VlmAssessment> deserializeVlmAssessment(std::string_view json_str);

} // namespace sar::msg
