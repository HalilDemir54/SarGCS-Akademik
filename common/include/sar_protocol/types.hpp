#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace sar::geo {

struct GeoPoint {
    double lat_deg{0.0};
    double lon_deg{0.0};
};

struct PixelPoint {
    double u_px{0.0};
    double v_px{0.0};
};

struct NormalizedBbox {
    double x{0.0};
    double y{0.0};
    double w{0.0};
    double h{0.0};
};

struct CameraIntrinsics {
    int width_px{1280};
    int height_px{720};
    double hfov_deg{102.0};
    double vfov_deg{67.0};
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
};

enum class MountFrame : std::uint8_t {
    BodyFixed = 0,
    EarthStabilized = 1,
    EarthYawStabilized = 2,
};

struct CameraMount {
    double pitch_deg{-75.0};
    double roll_deg{0.0};
    double yaw_deg{0.0};
    MountFrame frame{MountFrame::BodyFixed};
};

struct VehiclePose {
    double lat_deg{0.0};
    double lon_deg{0.0};
    double rel_alt_m{0.0};
    double yaw_deg{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};
};

enum class ProjectionMode : std::uint8_t {
    LevelVehicle = 0,
    AttitudeCompensated = 1,
};

} // namespace sar::geo

namespace sar::msg {

struct TimeSyncReq {
    std::uint64_t seq{0};
    std::int64_t t1_client_tx_ms{0};
};

struct TimeSyncResp {
    std::uint64_t seq{0};
    std::int64_t t1_client_tx_ms{0};
    std::int64_t t2_server_rx_ms{0};
    std::int64_t t3_server_tx_ms{0};
};

struct DetectionEvent {
    std::string event_uuid;
    std::uint32_t track_id{0};
    std::int64_t ts_capture_ms{0};
    std::int64_t ts_send_ms{0};
    double vehicle_lat{0.0};
    double vehicle_lon{0.0};
    double rel_alt_m{0.0};
    double yaw_deg{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};
    std::optional<double> target_lat;
    std::optional<double> target_lon;
    geo::CameraMount camera_mount{};
    double confidence{0.0};
    geo::NormalizedBbox bbox_norm{};
    geo::ProjectionMode geo_mode{geo::ProjectionMode::AttitudeCompensated};
    std::string model_name;
    std::uint32_t jpeg_size{0};
    std::string payload_sha256;
};

enum class DetectionAckStatus : std::uint8_t {
    Accepted = 0,
    DuplicateAck = 1,
    Rejected = 2,
};

struct DetectionAck {
    std::string event_uuid;
    DetectionAckStatus status{DetectionAckStatus::Accepted};
    std::int64_t gcs_rx_ms{0};
    std::string error_code;
    std::string message;
};

struct PiHealth {
    std::int64_t ts_ms{0};
    double fps{0.0};
    double cpu_temp_c{0.0};
    double cpu_load_pct{0.0};
    double mem_pct{0.0};
    std::uint32_t unsynced_count{0};
    std::int32_t wifi_rssi_dbm{0};
    bool camera_ok{false};
    bool mavlink_ok{false};
    std::string active_model;
    double dedup_radius_m{5.0};
    geo::CameraMount camera_mount{};
};

enum class VisionCmdAction : std::uint8_t {
    SetModel = 0,
    SetDedupRadius = 1,
    SetGeoMode = 2,
    SetCameraMount = 3,
    Pause = 4,
    Resume = 5,
    CaptureNow = 6,
};

struct VisionCmd {
    std::string cmd_id;
    VisionCmdAction action{VisionCmdAction::CaptureNow};
    std::string params_json{"{}"};
};

struct VisionCmdAck {
    std::string cmd_id;
    bool accepted{false};
    std::string message;
};

struct ErrorFrame {
    std::string code;
    std::string message;
    std::string ref_id;
};

struct VlmAssessment {
    std::string pozisyon{"belirsiz"};
    std::string hareket_ipucu{"belirsiz"};
    std::string gorunur_yaralanma{"belirsiz"};
    std::string yaralanma_notu;
    std::string cevre_enkaz;
    std::string ozet;
    std::string triyaj{"belirsiz"}; // kirmizi | sari | yesil | belirsiz
    std::string risk_analizi;
    bool tibbi_tani_degildir{true};
};

[[nodiscard]] std::string_view mountFrameToString(geo::MountFrame frame) noexcept;
[[nodiscard]] std::optional<geo::MountFrame> mountFrameFromString(std::string_view str) noexcept;

[[nodiscard]] std::string_view projectionModeToString(geo::ProjectionMode mode) noexcept;
[[nodiscard]] std::optional<geo::ProjectionMode> projectionModeFromString(std::string_view str) noexcept;

[[nodiscard]] std::string_view detectionAckStatusToString(DetectionAckStatus status) noexcept;
[[nodiscard]] std::optional<DetectionAckStatus> detectionAckStatusFromString(std::string_view str) noexcept;

[[nodiscard]] std::string_view visionCmdActionToString(VisionCmdAction action) noexcept;
[[nodiscard]] std::optional<VisionCmdAction> visionCmdActionFromString(std::string_view str) noexcept;

} // namespace sar::msg
