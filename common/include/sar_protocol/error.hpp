#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace sar {

enum class ErrorCode : std::uint16_t {
    Ok = 0,
    InvalidMagic,
    UnsupportedVersion,
    UnknownMessageType,
    HeaderTooLarge,
    PayloadTooLarge,
    InvalidJson,
    MissingRequiredField,
    InvalidFieldValue,
    PayloadSizeMismatch,
    IdempotencyConflict,
    InvalidCoordinate,
    InvalidAltitude,
    RayAboveHorizon,
    InvalidCameraIntrinsics,
    InvalidCameraMount,
    GroundRangeExceeded,
};

struct ProtocolError {
    ErrorCode code{ErrorCode::Ok};
    std::string message;
};

template <typename T>
struct Result {
    std::optional<T> value;
    ProtocolError error{};

    [[nodiscard]] bool ok() const noexcept { return value.has_value(); }
    [[nodiscard]] explicit operator bool() const noexcept { return ok(); }

    [[nodiscard]] static Result<T> makeOk(T val) {
        return Result<T>{std::move(val), ProtocolError{ErrorCode::Ok, {}}};
    }

    [[nodiscard]] static Result<T> makeErr(ErrorCode code, std::string msg) {
        return Result<T>{std::nullopt, ProtocolError{code, std::move(msg)}};
    }
};

[[nodiscard]] std::string_view errorCodeToString(ErrorCode code) noexcept;

} // namespace sar
