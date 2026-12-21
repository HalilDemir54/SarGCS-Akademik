#include "sar_protocol/error.hpp"
#include "sar_protocol/types.hpp"

namespace sar {

std::string_view errorCodeToString(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::Ok: return "OK";
        case ErrorCode::InvalidMagic: return "INVALID_MAGIC";
        case ErrorCode::UnsupportedVersion: return "UNSUPPORTED_VERSION";
        case ErrorCode::UnknownMessageType: return "UNKNOWN_MESSAGE_TYPE";
        case ErrorCode::HeaderTooLarge: return "HEADER_TOO_LARGE";
        case ErrorCode::PayloadTooLarge: return "PAYLOAD_TOO_LARGE";
        case ErrorCode::InvalidJson: return "INVALID_JSON";
        case ErrorCode::MissingRequiredField: return "MISSING_REQUIRED_FIELD";
        case ErrorCode::InvalidFieldValue: return "INVALID_FIELD_VALUE";
        case ErrorCode::PayloadSizeMismatch: return "PAYLOAD_SIZE_MISMATCH";
        case ErrorCode::IdempotencyConflict: return "IDEMPOTENCY_CONFLICT";
        case ErrorCode::InvalidCoordinate: return "INVALID_COORDINATE";
        case ErrorCode::InvalidAltitude: return "INVALID_ALTITUDE";
        case ErrorCode::RayAboveHorizon: return "RAY_ABOVE_HORIZON";
        case ErrorCode::InvalidCameraIntrinsics: return "INVALID_CAMERA_INTRINSICS";
        case ErrorCode::InvalidCameraMount: return "INVALID_CAMERA_MOUNT";
        case ErrorCode::GroundRangeExceeded: return "GROUND_RANGE_EXCEEDED";
    }
    return "UNKNOWN_ERROR";
}

} // namespace sar

namespace sar::msg {

std::string_view mountFrameToString(geo::MountFrame frame) noexcept {
    switch (frame) {
        case geo::MountFrame::BodyFixed: return "body_fixed";
        case geo::MountFrame::EarthStabilized: return "earth_stabilized";
        case geo::MountFrame::EarthYawStabilized: return "earth_yaw_stabilized";
    }
    return "body_fixed";
}

std::optional<geo::MountFrame> mountFrameFromString(std::string_view str) noexcept {
    if (str == "body_fixed") return geo::MountFrame::BodyFixed;
    if (str == "earth_stabilized") return geo::MountFrame::EarthStabilized;
    if (str == "earth_yaw_stabilized") return geo::MountFrame::EarthYawStabilized;
    return std::nullopt;
}

std::string_view projectionModeToString(geo::ProjectionMode mode) noexcept {
    switch (mode) {
        case geo::ProjectionMode::LevelVehicle: return "level_vehicle";
        case geo::ProjectionMode::AttitudeCompensated: return "attitude_compensated";
    }
    return "attitude_compensated";
}

std::optional<geo::ProjectionMode> projectionModeFromString(std::string_view str) noexcept {
    if (str == "level_vehicle") return geo::ProjectionMode::LevelVehicle;
    if (str == "attitude_compensated") return geo::ProjectionMode::AttitudeCompensated;
    return std::nullopt;
}

std::string_view detectionAckStatusToString(DetectionAckStatus status) noexcept {
    switch (status) {
        case DetectionAckStatus::Accepted: return "ACCEPTED";
        case DetectionAckStatus::DuplicateAck: return "DUPLICATE_ACK";
        case DetectionAckStatus::Rejected: return "REJECTED";
    }
    return "REJECTED";
}

std::optional<DetectionAckStatus> detectionAckStatusFromString(std::string_view str) noexcept {
    if (str == "ACCEPTED") return DetectionAckStatus::Accepted;
    if (str == "DUPLICATE_ACK") return DetectionAckStatus::DuplicateAck;
    if (str == "REJECTED") return DetectionAckStatus::Rejected;
    return std::nullopt;
}

std::string_view visionCmdActionToString(VisionCmdAction action) noexcept {
    switch (action) {
        case VisionCmdAction::SetModel: return "SET_MODEL";
        case VisionCmdAction::SetDedupRadius: return "SET_DEDUP_RADIUS";
        case VisionCmdAction::SetGeoMode: return "SET_GEO_MODE";
        case VisionCmdAction::SetCameraMount: return "SET_CAMERA_MOUNT";
        case VisionCmdAction::Pause: return "PAUSE";
        case VisionCmdAction::Resume: return "RESUME";
        case VisionCmdAction::CaptureNow: return "CAPTURE_NOW";
    }
    return "CAPTURE_NOW";
}

std::optional<VisionCmdAction> visionCmdActionFromString(std::string_view str) noexcept {
    if (str == "SET_MODEL") return VisionCmdAction::SetModel;
    if (str == "SET_DEDUP_RADIUS") return VisionCmdAction::SetDedupRadius;
    if (str == "SET_GEO_MODE") return VisionCmdAction::SetGeoMode;
    if (str == "SET_CAMERA_MOUNT") return VisionCmdAction::SetCameraMount;
    if (str == "PAUSE") return VisionCmdAction::Pause;
    if (str == "RESUME") return VisionCmdAction::Resume;
    if (str == "CAPTURE_NOW") return VisionCmdAction::CaptureNow;
    return std::nullopt;
}

} // namespace sar::msg
