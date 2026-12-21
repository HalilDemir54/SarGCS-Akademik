#include "sar_protocol/messages.hpp"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include <nlohmann/json.hpp>

namespace sar::msg {
namespace {

using Json = nlohmann::json;

[[nodiscard]] Result<Json> parseJsonObject(std::string_view json_str) {
    try {
        Json parsed = Json::parse(json_str.begin(), json_str.end());
        if (!parsed.is_object()) {
            return Result<Json>::makeErr(ErrorCode::InvalidJson, "JSON root must be an object");
        }
        return Result<Json>::makeOk(std::move(parsed));
    } catch (const Json::exception& e) {
        return Result<Json>::makeErr(ErrorCode::InvalidJson, e.what());
    }
}

[[nodiscard]] Result<std::string> dumpJson(const Json& j) {
    try {
        return Result<std::string>::makeOk(j.dump());
    } catch (const Json::exception& e) {
        return Result<std::string>::makeErr(ErrorCode::InvalidJson, e.what());
    }
}

[[nodiscard]] Result<std::string> requireString(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<std::string>::makeErr(ErrorCode::MissingRequiredField,
                                            "Missing field: " + k);
    }
    if (!obj[k].is_string()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Field must be string: " + k);
    }
    return Result<std::string>::makeOk(obj[k].get<std::string>());
}

[[nodiscard]] Result<std::string> optionalString(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k) || obj[k].is_null()) {
        return Result<std::string>::makeOk(std::string{});
    }
    if (!obj[k].is_string()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Optional field must be string: " + k);
    }
    return Result<std::string>::makeOk(obj[k].get<std::string>());
}

[[nodiscard]] Result<bool> requireBool(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<bool>::makeErr(ErrorCode::MissingRequiredField, "Missing field: " + k);
    }
    if (!obj[k].is_boolean()) {
        return Result<bool>::makeErr(ErrorCode::InvalidFieldValue,
                                     "Field must be boolean: " + k);
    }
    return Result<bool>::makeOk(obj[k].get<bool>());
}

[[nodiscard]] Result<double> requireDouble(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<double>::makeErr(ErrorCode::MissingRequiredField, "Missing field: " + k);
    }
    if (!obj[k].is_number()) {
        return Result<double>::makeErr(ErrorCode::InvalidFieldValue,
                                       "Field must be finite number: " + k);
    }
    const double val = obj[k].get<double>();
    if (!std::isfinite(val)) {
        return Result<double>::makeErr(ErrorCode::InvalidFieldValue,
                                       "Field must be finite: " + k);
    }
    return Result<double>::makeOk(val);
}

[[nodiscard]] Result<std::int64_t> requireInt64(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<std::int64_t>::makeErr(ErrorCode::MissingRequiredField,
                                             "Missing field: " + k);
    }
    if (!obj[k].is_number_integer()) {
        return Result<std::int64_t>::makeErr(ErrorCode::InvalidFieldValue,
                                             "Field must be integer: " + k);
    }
    if (obj[k].is_number_unsigned() &&
        obj[k].get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
        return Result<std::int64_t>::makeErr(ErrorCode::InvalidFieldValue,
                                             "Signed int64 overflow in field: " + k);
    }
    return Result<std::int64_t>::makeOk(obj[k].get<std::int64_t>());
}

[[nodiscard]] Result<std::uint64_t> requireUInt64(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<std::uint64_t>::makeErr(ErrorCode::MissingRequiredField,
                                              "Missing field: " + k);
    }
    const auto& v = obj[k];
    if (!v.is_number_integer()) {
        return Result<std::uint64_t>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Field must be unsigned integer: " + k);
    }
    if (!v.is_number_unsigned() && v.get<std::int64_t>() < 0) {
        return Result<std::uint64_t>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Field must be >= 0: " + k);
    }
    return Result<std::uint64_t>::makeOk(v.get<std::uint64_t>());
}

[[nodiscard]] Result<std::uint32_t> requireUInt32(const Json& obj, std::string_view key) {
    const auto u64 = requireUInt64(obj, key);
    if (!u64.ok()) {
        return Result<std::uint32_t>::makeErr(u64.error.code, u64.error.message);
    }
    if (*u64.value > std::numeric_limits<std::uint32_t>::max()) {
        return Result<std::uint32_t>::makeErr(ErrorCode::InvalidFieldValue,
                                              "uint32 overflow in field: " + std::string(key));
    }
    return Result<std::uint32_t>::makeOk(static_cast<std::uint32_t>(*u64.value));
}

[[nodiscard]] Result<std::int32_t> requireInt32(const Json& obj, std::string_view key) {
    const auto i64 = requireInt64(obj, key);
    if (!i64.ok()) {
        return Result<std::int32_t>::makeErr(i64.error.code, i64.error.message);
    }
    if (*i64.value < std::numeric_limits<std::int32_t>::min() ||
        *i64.value > std::numeric_limits<std::int32_t>::max()) {
        return Result<std::int32_t>::makeErr(ErrorCode::InvalidFieldValue,
                                             "int32 out of range in field: " + std::string(key));
    }
    return Result<std::int32_t>::makeOk(static_cast<std::int32_t>(*i64.value));
}

[[nodiscard]] bool isValidHexSha256(std::string_view s) noexcept {
    if (s.empty()) {
        return true;
    }
    if (s.size() != 64) {
        return false;
    }
    for (unsigned char ch : s) {
        if (!std::isxdigit(ch)) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] ProtocolError validateCameraMount(const geo::CameraMount& m) {
    if (!std::isfinite(m.pitch_deg) || m.pitch_deg < -90.0 || m.pitch_deg > 90.0 ||
        !std::isfinite(m.roll_deg) || m.roll_deg < -90.0 || m.roll_deg > 90.0 ||
        !std::isfinite(m.yaw_deg) || m.yaw_deg < -180.0 || m.yaw_deg > 360.0) {
        return ProtocolError{ErrorCode::InvalidCameraMount,
                             "CameraMount angle out of valid range"};
    }
    if (m.frame != geo::MountFrame::BodyFixed &&
        m.frame != geo::MountFrame::EarthStabilized &&
        m.frame != geo::MountFrame::EarthYawStabilized) {
        return ProtocolError{ErrorCode::InvalidCameraMount, "Invalid MountFrame"};
    }
    return ProtocolError{ErrorCode::Ok, {}};
}

[[nodiscard]] Json mountToJson(const geo::CameraMount& m) {
    return Json{
        {"pitch_deg", m.pitch_deg},
        {"roll_deg", m.roll_deg},
        {"yaw_deg", m.yaw_deg},
        {"frame", mountFrameToString(m.frame)},
    };
}

[[nodiscard]] Result<geo::CameraMount> mountFromJson(const Json& obj, std::string_view key) {
    const std::string k(key);
    if (!obj.contains(k)) {
        return Result<geo::CameraMount>::makeErr(ErrorCode::MissingRequiredField,
                                                 "Missing field: " + k);
    }
    if (!obj[k].is_object()) {
        return Result<geo::CameraMount>::makeErr(ErrorCode::InvalidCameraMount,
                                                 "camera_mount must be a JSON object");
    }
    const Json& mobj = obj[k];
    const auto pitch = requireDouble(mobj, "pitch_deg");
    if (!pitch.ok()) return Result<geo::CameraMount>::makeErr(pitch.error.code, pitch.error.message);
    const auto roll = requireDouble(mobj, "roll_deg");
    if (!roll.ok()) return Result<geo::CameraMount>::makeErr(roll.error.code, roll.error.message);
    const auto yaw = requireDouble(mobj, "yaw_deg");
    if (!yaw.ok()) return Result<geo::CameraMount>::makeErr(yaw.error.code, yaw.error.message);
    const auto frame_str = requireString(mobj, "frame");
    if (!frame_str.ok()) {
        return Result<geo::CameraMount>::makeErr(frame_str.error.code, frame_str.error.message);
    }
    const auto frame = mountFrameFromString(*frame_str.value);
    if (!frame.has_value()) {
        return Result<geo::CameraMount>::makeErr(ErrorCode::InvalidCameraMount,
                                                 "Unknown camera_mount.frame: " + *frame_str.value);
    }

    geo::CameraMount m{*pitch.value, *roll.value, *yaw.value, *frame};
    if (const auto err = validateCameraMount(m); err.code != ErrorCode::Ok) {
        return Result<geo::CameraMount>::makeErr(err.code, err.message);
    }
    return Result<geo::CameraMount>::makeOk(m);
}

[[nodiscard]] ProtocolError validateDetectionEvent(const DetectionEvent& ev) {
    if (ev.event_uuid.empty()) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "event_uuid must not be empty"};
    }
    if (ev.ts_capture_ms <= 0 || ev.ts_send_ms < 0) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "Invalid event timestamp"};
    }
    if (!std::isfinite(ev.vehicle_lat) || ev.vehicle_lat < -90.0 || ev.vehicle_lat > 90.0 ||
        !std::isfinite(ev.vehicle_lon) || ev.vehicle_lon < -180.0 || ev.vehicle_lon > 180.0) {
        return ProtocolError{ErrorCode::InvalidCoordinate, "Invalid vehicle_lat or vehicle_lon"};
    }
    if (!std::isfinite(ev.rel_alt_m) || ev.rel_alt_m <= 0.0) {
        return ProtocolError{ErrorCode::InvalidAltitude, "rel_alt_m must be > 0"};
    }
    if (!std::isfinite(ev.yaw_deg) || ev.yaw_deg < -180.0 || ev.yaw_deg > 360.0 ||
        !std::isfinite(ev.roll_deg) || ev.roll_deg < -90.0 || ev.roll_deg > 90.0 ||
        !std::isfinite(ev.pitch_deg) || ev.pitch_deg < -90.0 || ev.pitch_deg > 90.0) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "Vehicle attitude out of range"};
    }
    if (ev.target_lat.has_value() != ev.target_lon.has_value()) {
        return ProtocolError{ErrorCode::InvalidFieldValue,
                             "target_lat and target_lon must both be present or both omitted"};
    }
    if (ev.target_lat.has_value()) {
        if (!std::isfinite(*ev.target_lat) || *ev.target_lat < -90.0 || *ev.target_lat > 90.0 ||
            !std::isfinite(*ev.target_lon) || *ev.target_lon < -180.0 || *ev.target_lon > 180.0) {
            return ProtocolError{ErrorCode::InvalidCoordinate, "Invalid target_lat or target_lon"};
        }
    }
    if (const auto merr = validateCameraMount(ev.camera_mount); merr.code != ErrorCode::Ok) {
        return merr;
    }
    if (!std::isfinite(ev.confidence) || ev.confidence < 0.0 || ev.confidence > 1.0) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "confidence must be in [0, 1]"};
    }
    const auto& b = ev.bbox_norm;
    if (!std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.w) || !std::isfinite(b.h) ||
        b.x < 0.0 || b.x > 1.0 || b.y < 0.0 || b.y > 1.0 ||
        b.w <= 0.0 || b.h <= 0.0 ||
        b.x + b.w > 1.0 + 1e-6 || b.y + b.h > 1.0 + 1e-6) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "bbox_norm out of [0, 1] bounds"};
    }
    if (ev.geo_mode != geo::ProjectionMode::LevelVehicle &&
        ev.geo_mode != geo::ProjectionMode::AttitudeCompensated) {
        return ProtocolError{ErrorCode::InvalidFieldValue, "Invalid geo_mode"};
    }
    if (!isValidHexSha256(ev.payload_sha256)) {
        return ProtocolError{ErrorCode::InvalidFieldValue,
                             "payload_sha256 must be empty or 64 hex characters"};
    }
    return ProtocolError{ErrorCode::Ok, {}};
}

} // namespace

Result<std::string> serializeTimeSyncReq(const TimeSyncReq& msg) {
    if (msg.t1_client_tx_ms <= 0) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "t1_client_tx_ms must be > 0");
    }
    const Json j{
        {"seq", msg.seq},
        {"t1_client_tx_ms", msg.t1_client_tx_ms},
    };
    return dumpJson(j);
}

Result<TimeSyncReq> deserializeTimeSyncReq(std::string_view json_str) {
    const auto obj = parseJsonObject(json_str);
    if (!obj.ok()) return Result<TimeSyncReq>::makeErr(obj.error.code, obj.error.message);

    const auto seq = requireUInt64(*obj.value, "seq");
    if (!seq.ok()) return Result<TimeSyncReq>::makeErr(seq.error.code, seq.error.message);
    const auto t1 = requireInt64(*obj.value, "t1_client_tx_ms");
    if (!t1.ok()) return Result<TimeSyncReq>::makeErr(t1.error.code, t1.error.message);
    if (*t1.value <= 0) {
        return Result<TimeSyncReq>::makeErr(ErrorCode::InvalidFieldValue,
                                            "t1_client_tx_ms must be > 0");
    }
    return Result<TimeSyncReq>::makeOk(TimeSyncReq{*seq.value, *t1.value});
}

Result<std::string> serializeTimeSyncResp(const TimeSyncResp& msg) {
    if (msg.t1_client_tx_ms <= 0 || msg.t2_server_rx_ms <= 0 ||
        msg.t3_server_tx_ms < msg.t2_server_rx_ms) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Invalid TimeSyncResp timestamps");
    }
    const Json j{
        {"seq", msg.seq},
        {"t1_client_tx_ms", msg.t1_client_tx_ms},
        {"t2_server_rx_ms", msg.t2_server_rx_ms},
        {"t3_server_tx_ms", msg.t3_server_tx_ms},
    };
    return dumpJson(j);
}

Result<TimeSyncResp> deserializeTimeSyncResp(std::string_view json_str) {
    const auto obj = parseJsonObject(json_str);
    if (!obj.ok()) return Result<TimeSyncResp>::makeErr(obj.error.code, obj.error.message);

    const auto seq = requireUInt64(*obj.value, "seq");
    if (!seq.ok()) return Result<TimeSyncResp>::makeErr(seq.error.code, seq.error.message);
    const auto t1 = requireInt64(*obj.value, "t1_client_tx_ms");
    if (!t1.ok()) return Result<TimeSyncResp>::makeErr(t1.error.code, t1.error.message);
    const auto t2 = requireInt64(*obj.value, "t2_server_rx_ms");
    if (!t2.ok()) return Result<TimeSyncResp>::makeErr(t2.error.code, t2.error.message);
    const auto t3 = requireInt64(*obj.value, "t3_server_tx_ms");
    if (!t3.ok()) return Result<TimeSyncResp>::makeErr(t3.error.code, t3.error.message);

    if (*t1.value <= 0 || *t2.value <= 0 || *t3.value < *t2.value) {
        return Result<TimeSyncResp>::makeErr(ErrorCode::InvalidFieldValue,
                                             "Invalid TimeSyncResp timestamps");
    }
    return Result<TimeSyncResp>::makeOk(
        TimeSyncResp{*seq.value, *t1.value, *t2.value, *t3.value});
}

Result<std::string> serializeDetectionEvent(const DetectionEvent& msg) {
    if (const auto err = validateDetectionEvent(msg); err.code != ErrorCode::Ok) {
        return Result<std::string>::makeErr(err.code, err.message);
    }

    Json j{
        {"event_uuid", msg.event_uuid},
        {"track_id", msg.track_id},
        {"ts_capture_ms", msg.ts_capture_ms},
        {"ts_send_ms", msg.ts_send_ms},
        {"vehicle_lat", msg.vehicle_lat},
        {"vehicle_lon", msg.vehicle_lon},
        {"rel_alt_m", msg.rel_alt_m},
        {"yaw_deg", msg.yaw_deg},
        {"roll_deg", msg.roll_deg},
        {"pitch_deg", msg.pitch_deg},
        {"camera_mount", mountToJson(msg.camera_mount)},
        {"confidence", msg.confidence},
        {"bbox_norm", {msg.bbox_norm.x, msg.bbox_norm.y, msg.bbox_norm.w, msg.bbox_norm.h}},
        {"geo_mode", projectionModeToString(msg.geo_mode)},
        {"model_name", msg.model_name},
        {"jpeg_size", msg.jpeg_size},
        {"payload_sha256", msg.payload_sha256},
    };
    if (msg.target_lat.has_value() && msg.target_lon.has_value()) {
        j["target_lat"] = *msg.target_lat;
        j["target_lon"] = *msg.target_lon;
    }
    return dumpJson(j);
}

Result<DetectionEvent> deserializeDetectionEvent(std::string_view json_str,
                                                 std::size_t actual_payload_size) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) {
        return Result<DetectionEvent>::makeErr(obj_res.error.code, obj_res.error.message);
    }
    const Json& obj = *obj_res.value;

    DetectionEvent ev;
    const auto uuid = requireString(obj, "event_uuid");
    if (!uuid.ok()) return Result<DetectionEvent>::makeErr(uuid.error.code, uuid.error.message);
    ev.event_uuid = *uuid.value;

    const auto track_id = requireUInt32(obj, "track_id");
    if (!track_id.ok()) return Result<DetectionEvent>::makeErr(track_id.error.code, track_id.error.message);
    ev.track_id = *track_id.value;

    const auto ts_cap = requireInt64(obj, "ts_capture_ms");
    if (!ts_cap.ok()) return Result<DetectionEvent>::makeErr(ts_cap.error.code, ts_cap.error.message);
    ev.ts_capture_ms = *ts_cap.value;

    const auto ts_send = requireInt64(obj, "ts_send_ms");
    if (!ts_send.ok()) return Result<DetectionEvent>::makeErr(ts_send.error.code, ts_send.error.message);
    ev.ts_send_ms = *ts_send.value;

    const auto vlat = requireDouble(obj, "vehicle_lat");
    if (!vlat.ok()) return Result<DetectionEvent>::makeErr(vlat.error.code, vlat.error.message);
    ev.vehicle_lat = *vlat.value;

    const auto vlon = requireDouble(obj, "vehicle_lon");
    if (!vlon.ok()) return Result<DetectionEvent>::makeErr(vlon.error.code, vlon.error.message);
    ev.vehicle_lon = *vlon.value;

    const auto alt = requireDouble(obj, "rel_alt_m");
    if (!alt.ok()) return Result<DetectionEvent>::makeErr(alt.error.code, alt.error.message);
    ev.rel_alt_m = *alt.value;

    const auto yaw = requireDouble(obj, "yaw_deg");
    if (!yaw.ok()) return Result<DetectionEvent>::makeErr(yaw.error.code, yaw.error.message);
    ev.yaw_deg = *yaw.value;

    const auto roll = requireDouble(obj, "roll_deg");
    if (!roll.ok()) return Result<DetectionEvent>::makeErr(roll.error.code, roll.error.message);
    ev.roll_deg = *roll.value;

    const auto pitch = requireDouble(obj, "pitch_deg");
    if (!pitch.ok()) return Result<DetectionEvent>::makeErr(pitch.error.code, pitch.error.message);
    ev.pitch_deg = *pitch.value;

    if (obj.contains("target_lat") && !obj["target_lat"].is_null()) {
        const auto tlat = requireDouble(obj, "target_lat");
        if (!tlat.ok()) return Result<DetectionEvent>::makeErr(tlat.error.code, tlat.error.message);
        ev.target_lat = *tlat.value;
    }
    if (obj.contains("target_lon") && !obj["target_lon"].is_null()) {
        const auto tlon = requireDouble(obj, "target_lon");
        if (!tlon.ok()) return Result<DetectionEvent>::makeErr(tlon.error.code, tlon.error.message);
        ev.target_lon = *tlon.value;
    }

    const auto mount = mountFromJson(obj, "camera_mount");
    if (!mount.ok()) return Result<DetectionEvent>::makeErr(mount.error.code, mount.error.message);
    ev.camera_mount = *mount.value;

    const auto conf = requireDouble(obj, "confidence");
    if (!conf.ok()) return Result<DetectionEvent>::makeErr(conf.error.code, conf.error.message);
    ev.confidence = *conf.value;

    if (!obj.contains("bbox_norm")) {
        return Result<DetectionEvent>::makeErr(ErrorCode::MissingRequiredField,
                                               "Missing field: bbox_norm");
    }
    if (!obj["bbox_norm"].is_array() || obj["bbox_norm"].size() != 4) {
        return Result<DetectionEvent>::makeErr(ErrorCode::InvalidFieldValue,
                                               "bbox_norm must be an array of 4 numbers");
    }
    for (std::size_t i = 0; i < 4; ++i) {
        if (!obj["bbox_norm"][i].is_number()) {
            return Result<DetectionEvent>::makeErr(ErrorCode::InvalidFieldValue,
                                                   "bbox_norm elements must be numbers");
        }
    }
    ev.bbox_norm = geo::NormalizedBbox{
        obj["bbox_norm"][0].get<double>(),
        obj["bbox_norm"][1].get<double>(),
        obj["bbox_norm"][2].get<double>(),
        obj["bbox_norm"][3].get<double>(),
    };

    const auto mode_str = requireString(obj, "geo_mode");
    if (!mode_str.ok()) return Result<DetectionEvent>::makeErr(mode_str.error.code, mode_str.error.message);
    const auto gmode = projectionModeFromString(*mode_str.value);
    if (!gmode.has_value()) {
        return Result<DetectionEvent>::makeErr(ErrorCode::InvalidFieldValue,
                                               "Unknown geo_mode: " + *mode_str.value);
    }
    ev.geo_mode = *gmode;

    const auto model = requireString(obj, "model_name");
    if (!model.ok()) return Result<DetectionEvent>::makeErr(model.error.code, model.error.message);
    ev.model_name = *model.value;

    const auto jsize = requireUInt32(obj, "jpeg_size");
    if (!jsize.ok()) return Result<DetectionEvent>::makeErr(jsize.error.code, jsize.error.message);
    ev.jpeg_size = *jsize.value;

    const auto sha = optionalString(obj, "payload_sha256");
    if (!sha.ok()) return Result<DetectionEvent>::makeErr(sha.error.code, sha.error.message);
    ev.payload_sha256 = *sha.value;

    if (const auto err = validateDetectionEvent(ev); err.code != ErrorCode::Ok) {
        return Result<DetectionEvent>::makeErr(err.code, err.message);
    }

    if (static_cast<std::size_t>(ev.jpeg_size) != actual_payload_size) {
        return Result<DetectionEvent>::makeErr(ErrorCode::PayloadSizeMismatch,
                                               "jpeg_size does not match binary payload size");
    }

    return Result<DetectionEvent>::makeOk(std::move(ev));
}

Result<std::string> serializeDetectionAck(const DetectionAck& msg) {
    if (msg.event_uuid.empty()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "event_uuid must not be empty");
    }
    const Json j{
        {"event_uuid", msg.event_uuid},
        {"status", detectionAckStatusToString(msg.status)},
        {"gcs_rx_ms", msg.gcs_rx_ms},
        {"error_code", msg.error_code},
        {"message", msg.message},
    };
    return dumpJson(j);
}

Result<DetectionAck> deserializeDetectionAck(std::string_view json_str) {
    const auto obj = parseJsonObject(json_str);
    if (!obj.ok()) return Result<DetectionAck>::makeErr(obj.error.code, obj.error.message);

    const auto uuid = requireString(*obj.value, "event_uuid");
    if (!uuid.ok()) return Result<DetectionAck>::makeErr(uuid.error.code, uuid.error.message);
    if (uuid.value->empty()) {
        return Result<DetectionAck>::makeErr(ErrorCode::InvalidFieldValue,
                                             "event_uuid must not be empty");
    }

    const auto st_str = requireString(*obj.value, "status");
    if (!st_str.ok()) return Result<DetectionAck>::makeErr(st_str.error.code, st_str.error.message);
    const auto status = detectionAckStatusFromString(*st_str.value);
    if (!status.has_value()) {
        return Result<DetectionAck>::makeErr(ErrorCode::InvalidFieldValue,
                                             "Unknown DetectionAck status");
    }

    const auto gcs_rx = requireInt64(*obj.value, "gcs_rx_ms");
    if (!gcs_rx.ok()) return Result<DetectionAck>::makeErr(gcs_rx.error.code, gcs_rx.error.message);

    const auto err_code = optionalString(*obj.value, "error_code");
    if (!err_code.ok()) return Result<DetectionAck>::makeErr(err_code.error.code, err_code.error.message);

    const auto msg = optionalString(*obj.value, "message");
    if (!msg.ok()) return Result<DetectionAck>::makeErr(msg.error.code, msg.error.message);

    return Result<DetectionAck>::makeOk(DetectionAck{
        .event_uuid = *uuid.value,
        .status = *status,
        .gcs_rx_ms = *gcs_rx.value,
        .error_code = *err_code.value,
        .message = *msg.value,
    });
}

Result<std::string> serializePiHealth(const PiHealth& msg) {
    if (msg.ts_ms <= 0 || !std::isfinite(msg.fps) || msg.fps < 0.0 ||
        !std::isfinite(msg.cpu_temp_c) ||
        !std::isfinite(msg.cpu_load_pct) || msg.cpu_load_pct < 0.0 || msg.cpu_load_pct > 100.0 ||
        !std::isfinite(msg.mem_pct) || msg.mem_pct < 0.0 || msg.mem_pct > 100.0 ||
        !std::isfinite(msg.dedup_radius_m) || msg.dedup_radius_m < 0.0) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "PiHealth field out of valid bounds");
    }
    if (const auto merr = validateCameraMount(msg.camera_mount); merr.code != ErrorCode::Ok) {
        return Result<std::string>::makeErr(merr.code, merr.message);
    }

    const Json j{
        {"ts_ms", msg.ts_ms},
        {"fps", msg.fps},
        {"cpu_temp_c", msg.cpu_temp_c},
        {"cpu_load_pct", msg.cpu_load_pct},
        {"mem_pct", msg.mem_pct},
        {"unsynced_count", msg.unsynced_count},
        {"wifi_rssi_dbm", msg.wifi_rssi_dbm},
        {"camera_ok", msg.camera_ok},
        {"mavlink_ok", msg.mavlink_ok},
        {"active_model", msg.active_model},
        {"dedup_radius_m", msg.dedup_radius_m},
        {"camera_mount", mountToJson(msg.camera_mount)},
    };
    return dumpJson(j);
}

Result<PiHealth> deserializePiHealth(std::string_view json_str) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) return Result<PiHealth>::makeErr(obj_res.error.code, obj_res.error.message);
    const Json& obj = *obj_res.value;

    PiHealth h;
    const auto ts = requireInt64(obj, "ts_ms");
    if (!ts.ok()) return Result<PiHealth>::makeErr(ts.error.code, ts.error.message);
    h.ts_ms = *ts.value;

    const auto fps = requireDouble(obj, "fps");
    if (!fps.ok()) return Result<PiHealth>::makeErr(fps.error.code, fps.error.message);
    h.fps = *fps.value;

    const auto temp = requireDouble(obj, "cpu_temp_c");
    if (!temp.ok()) return Result<PiHealth>::makeErr(temp.error.code, temp.error.message);
    h.cpu_temp_c = *temp.value;

    const auto load = requireDouble(obj, "cpu_load_pct");
    if (!load.ok()) return Result<PiHealth>::makeErr(load.error.code, load.error.message);
    h.cpu_load_pct = *load.value;

    const auto mem = requireDouble(obj, "mem_pct");
    if (!mem.ok()) return Result<PiHealth>::makeErr(mem.error.code, mem.error.message);
    h.mem_pct = *mem.value;

    const auto unsynced = requireUInt32(obj, "unsynced_count");
    if (!unsynced.ok()) return Result<PiHealth>::makeErr(unsynced.error.code, unsynced.error.message);
    h.unsynced_count = *unsynced.value;

    const auto rssi = requireInt32(obj, "wifi_rssi_dbm");
    if (!rssi.ok()) return Result<PiHealth>::makeErr(rssi.error.code, rssi.error.message);
    h.wifi_rssi_dbm = *rssi.value;

    const auto cam_ok = requireBool(obj, "camera_ok");
    if (!cam_ok.ok()) return Result<PiHealth>::makeErr(cam_ok.error.code, cam_ok.error.message);
    h.camera_ok = *cam_ok.value;

    const auto mav_ok = requireBool(obj, "mavlink_ok");
    if (!mav_ok.ok()) return Result<PiHealth>::makeErr(mav_ok.error.code, mav_ok.error.message);
    h.mavlink_ok = *mav_ok.value;

    const auto model = requireString(obj, "active_model");
    if (!model.ok()) return Result<PiHealth>::makeErr(model.error.code, model.error.message);
    h.active_model = *model.value;

    const auto rad = requireDouble(obj, "dedup_radius_m");
    if (!rad.ok()) return Result<PiHealth>::makeErr(rad.error.code, rad.error.message);
    h.dedup_radius_m = *rad.value;

    const auto mount = mountFromJson(obj, "camera_mount");
    if (!mount.ok()) return Result<PiHealth>::makeErr(mount.error.code, mount.error.message);
    h.camera_mount = *mount.value;

    if (h.ts_ms <= 0 || h.fps < 0.0 || h.cpu_load_pct < 0.0 || h.cpu_load_pct > 100.0 ||
        h.mem_pct < 0.0 || h.mem_pct > 100.0 || h.dedup_radius_m < 0.0) {
        return Result<PiHealth>::makeErr(ErrorCode::InvalidFieldValue,
                                         "PiHealth field out of valid bounds");
    }

    return Result<PiHealth>::makeOk(std::move(h));
}

Result<std::string> serializeVisionCmd(const VisionCmd& msg) {
    if (msg.cmd_id.empty()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "cmd_id must not be empty");
    }
    const std::string_view params_src =
        msg.params_json.empty() ? std::string_view{"{}"} : std::string_view{msg.params_json};
    const auto params_obj = parseJsonObject(params_src);
    if (!params_obj.ok()) {
        return Result<std::string>::makeErr(params_obj.error.code, params_obj.error.message);
    }
    const Json j{
        {"cmd_id", msg.cmd_id},
        {"action", visionCmdActionToString(msg.action)},
        {"params", *params_obj.value},
    };
    return dumpJson(j);
}

Result<VisionCmd> deserializeVisionCmd(std::string_view json_str) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) return Result<VisionCmd>::makeErr(obj_res.error.code, obj_res.error.message);
    const Json& obj = *obj_res.value;

    const auto cmd_id = requireString(obj, "cmd_id");
    if (!cmd_id.ok()) return Result<VisionCmd>::makeErr(cmd_id.error.code, cmd_id.error.message);
    if (cmd_id.value->empty()) {
        return Result<VisionCmd>::makeErr(ErrorCode::InvalidFieldValue, "cmd_id must not be empty");
    }

    const auto action_str = requireString(obj, "action");
    if (!action_str.ok()) return Result<VisionCmd>::makeErr(action_str.error.code, action_str.error.message);
    const auto action = visionCmdActionFromString(*action_str.value);
    if (!action.has_value()) {
        return Result<VisionCmd>::makeErr(ErrorCode::InvalidFieldValue,
                                          "Unknown VisionCmd action: " + *action_str.value);
    }

    std::string params_dump = "{}";
    if (obj.contains("params")) {
        if (!obj["params"].is_object()) {
            return Result<VisionCmd>::makeErr(ErrorCode::InvalidFieldValue,
                                              "VisionCmd params must be a JSON object");
        }
        const auto dumped = dumpJson(obj["params"]);
        if (!dumped.ok()) {
            return Result<VisionCmd>::makeErr(dumped.error.code, dumped.error.message);
        }
        params_dump = *dumped.value;
    }

    return Result<VisionCmd>::makeOk(VisionCmd{
        .cmd_id = *cmd_id.value,
        .action = *action,
        .params_json = std::move(params_dump),
    });
}

Result<std::string> serializeVisionCmdAck(const VisionCmdAck& msg) {
    if (msg.cmd_id.empty()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "cmd_id must not be empty");
    }
    const Json j{
        {"cmd_id", msg.cmd_id},
        {"accepted", msg.accepted},
        {"message", msg.message},
    };
    return dumpJson(j);
}

Result<VisionCmdAck> deserializeVisionCmdAck(std::string_view json_str) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) return Result<VisionCmdAck>::makeErr(obj_res.error.code, obj_res.error.message);
    const Json& obj = *obj_res.value;

    const auto cmd_id = requireString(obj, "cmd_id");
    if (!cmd_id.ok()) return Result<VisionCmdAck>::makeErr(cmd_id.error.code, cmd_id.error.message);
    if (cmd_id.value->empty()) {
        return Result<VisionCmdAck>::makeErr(ErrorCode::InvalidFieldValue, "cmd_id must not be empty");
    }

    const auto accepted = requireBool(obj, "accepted");
    if (!accepted.ok()) return Result<VisionCmdAck>::makeErr(accepted.error.code, accepted.error.message);

    const auto msg = optionalString(obj, "message");
    if (!msg.ok()) return Result<VisionCmdAck>::makeErr(msg.error.code, msg.error.message);

    return Result<VisionCmdAck>::makeOk(VisionCmdAck{*cmd_id.value, *accepted.value, *msg.value});
}

Result<std::string> serializeErrorFrame(const ErrorFrame& msg) {
    if (msg.code.empty()) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue, "code must not be empty");
    }
    const Json j{
        {"code", msg.code},
        {"message", msg.message},
        {"ref_id", msg.ref_id},
    };
    return dumpJson(j);
}

Result<ErrorFrame> deserializeErrorFrame(std::string_view json_str) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) return Result<ErrorFrame>::makeErr(obj_res.error.code, obj_res.error.message);
    const Json& obj = *obj_res.value;

    const auto code = requireString(obj, "code");
    if (!code.ok()) return Result<ErrorFrame>::makeErr(code.error.code, code.error.message);
    if (code.value->empty()) {
        return Result<ErrorFrame>::makeErr(ErrorCode::InvalidFieldValue, "code must not be empty");
    }
    const auto msg = requireString(obj, "message");
    if (!msg.ok()) return Result<ErrorFrame>::makeErr(msg.error.code, msg.error.message);
    const auto ref = optionalString(obj, "ref_id");
    if (!ref.ok()) return Result<ErrorFrame>::makeErr(ref.error.code, ref.error.message);

    return Result<ErrorFrame>::makeOk(ErrorFrame{*code.value, *msg.value, *ref.value});
}

Result<std::string> serializeVlmAssessment(const VlmAssessment& msg) {
    if (msg.pozisyon != "yatiyor" && msg.pozisyon != "yat\xC4\xB1yor" &&
        msg.pozisyon != "oturuyor" && msg.pozisyon != "ayakta" &&
        msg.pozisyon != "belirsiz") {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Invalid VlmAssessment.pozisyon");
    }
    if ((msg.hareket_ipucu != "var" && msg.hareket_ipucu != "yok" &&
         msg.hareket_ipucu != "belirsiz") ||
        (msg.gorunur_yaralanma != "var" && msg.gorunur_yaralanma != "yok" &&
         msg.gorunur_yaralanma != "belirsiz")) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Invalid VlmAssessment enum field");
    }
    if (msg.triyaj != "kirmizi" && msg.triyaj != "sari" &&
        msg.triyaj != "yesil" && msg.triyaj != "belirsiz") {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "Invalid VlmAssessment.triyaj");
    }
    if (!msg.tibbi_tani_degildir) {
        return Result<std::string>::makeErr(ErrorCode::InvalidFieldValue,
                                            "tibbi_tani_degildir must be true");
    }

    const Json j{
        {"pozisyon", msg.pozisyon},
        {"hareket_ipucu", msg.hareket_ipucu},
        {"gorunur_yaralanma", msg.gorunur_yaralanma},
        {"yaralanma_notu", msg.yaralanma_notu},
        {"cevre_enkaz", msg.cevre_enkaz},
        {"ozet", msg.ozet},
        {"triyaj", msg.triyaj},
        {"risk_analizi", msg.risk_analizi},
        {"tibbi_tani_degildir", msg.tibbi_tani_degildir},
    };
    return dumpJson(j);
}

Result<VlmAssessment> deserializeVlmAssessment(std::string_view json_str) {
    const auto obj_res = parseJsonObject(json_str);
    if (!obj_res.ok()) return Result<VlmAssessment>::makeErr(obj_res.error.code, obj_res.error.message);
    const Json& obj = *obj_res.value;

    const auto poz = requireString(obj, "pozisyon");
    if (!poz.ok()) return Result<VlmAssessment>::makeErr(poz.error.code, poz.error.message);
    const auto har = requireString(obj, "hareket_ipucu");
    if (!har.ok()) return Result<VlmAssessment>::makeErr(har.error.code, har.error.message);
    const auto yar = requireString(obj, "gorunur_yaralanma");
    if (!yar.ok()) return Result<VlmAssessment>::makeErr(yar.error.code, yar.error.message);
    const auto ynot = requireString(obj, "yaralanma_notu");
    if (!ynot.ok()) return Result<VlmAssessment>::makeErr(ynot.error.code, ynot.error.message);
    const auto cev = requireString(obj, "cevre_enkaz");
    if (!cev.ok()) return Result<VlmAssessment>::makeErr(cev.error.code, cev.error.message);
    const auto ozet = requireString(obj, "ozet");
    if (!ozet.ok()) return Result<VlmAssessment>::makeErr(ozet.error.code, ozet.error.message);
    const auto triyaj = optionalString(obj, "triyaj");
    if (!triyaj.ok()) return Result<VlmAssessment>::makeErr(triyaj.error.code, triyaj.error.message);
    const auto risk = optionalString(obj, "risk_analizi");
    if (!risk.ok()) return Result<VlmAssessment>::makeErr(risk.error.code, risk.error.message);
    const auto disc = requireBool(obj, "tibbi_tani_degildir");
    if (!disc.ok()) return Result<VlmAssessment>::makeErr(disc.error.code, disc.error.message);

    VlmAssessment v{
        .pozisyon = *poz.value,
        .hareket_ipucu = *har.value,
        .gorunur_yaralanma = *yar.value,
        .yaralanma_notu = *ynot.value,
        .cevre_enkaz = *cev.value,
        .ozet = *ozet.value,
        .triyaj = triyaj.value->empty() ? std::string("belirsiz") : *triyaj.value,
        .risk_analizi = *risk.value,
        .tibbi_tani_degildir = *disc.value,
    };

    if (v.pozisyon != "yatiyor" && v.pozisyon != "yat\xC4\xB1yor" &&
        v.pozisyon != "oturuyor" && v.pozisyon != "ayakta" &&
        v.pozisyon != "belirsiz") {
        return Result<VlmAssessment>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Invalid VlmAssessment.pozisyon");
    }
    if ((v.hareket_ipucu != "var" && v.hareket_ipucu != "yok" &&
         v.hareket_ipucu != "belirsiz") ||
        (v.gorunur_yaralanma != "var" && v.gorunur_yaralanma != "yok" &&
         v.gorunur_yaralanma != "belirsiz")) {
        return Result<VlmAssessment>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Invalid VlmAssessment enum field");
    }
    if (v.triyaj != "kirmizi" && v.triyaj != "sari" &&
        v.triyaj != "yesil" && v.triyaj != "belirsiz") {
        return Result<VlmAssessment>::makeErr(ErrorCode::InvalidFieldValue,
                                              "Invalid VlmAssessment.triyaj");
    }
    if (!v.tibbi_tani_degildir) {
        return Result<VlmAssessment>::makeErr(ErrorCode::InvalidFieldValue,
                                              "tibbi_tani_degildir must be true");
    }

    return Result<VlmAssessment>::makeOk(std::move(v));
}

} // namespace sar::msg
