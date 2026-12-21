#pragma once

#include <cstdint>
#include <optional>

#include <QLatin1StringView>
#include <QMetaType>
#include <QString>
#include <QStringView>

#include "sar_protocol/types.hpp"

namespace sar::gcs {

enum class OperatorStatus : std::uint8_t {
    Pending = 0,
    Confirmed = 1,
    FalsePositive = 2,
};

[[nodiscard]] inline QString operatorStatusToString(OperatorStatus status) {
    switch (status) {
        case OperatorStatus::Pending:
            return QStringLiteral("pending");
        case OperatorStatus::Confirmed:
            return QStringLiteral("confirmed");
        case OperatorStatus::FalsePositive:
            return QStringLiteral("false_positive");
    }
    return QStringLiteral("pending");
}

[[nodiscard]] inline std::optional<OperatorStatus> operatorStatusFromString(QStringView str) {
    const QStringView trimmed = str.trimmed();
    if (trimmed == QLatin1StringView("pending")) {
        return OperatorStatus::Pending;
    }
    if (trimmed == QLatin1StringView("confirmed")) {
        return OperatorStatus::Confirmed;
    }
    if (trimmed == QLatin1StringView("false_positive")) {
        return OperatorStatus::FalsePositive;
    }
    return std::nullopt;
}

enum class VlmStatus : std::uint8_t {
    NotRun = 0,
    Queued = 1,
    Running = 2,
    Completed = 3,
    Failed = 4,
    Unavailable = 5,
};

[[nodiscard]] inline QString vlmStatusToString(VlmStatus status) {
    switch (status) {
        case VlmStatus::NotRun:
            return QStringLiteral("not_run");
        case VlmStatus::Queued:
            return QStringLiteral("queued");
        case VlmStatus::Running:
            return QStringLiteral("running");
        case VlmStatus::Completed:
            return QStringLiteral("completed");
        case VlmStatus::Failed:
            return QStringLiteral("failed");
        case VlmStatus::Unavailable:
            return QStringLiteral("unavailable");
    }
    return QStringLiteral("not_run");
}

[[nodiscard]] inline std::optional<VlmStatus> vlmStatusFromString(QStringView str) {
    const QStringView trimmed = str.trimmed();
    if (trimmed == QLatin1StringView("not_run")) {
        return VlmStatus::NotRun;
    }
    if (trimmed == QLatin1StringView("queued")) {
        return VlmStatus::Queued;
    }
    if (trimmed == QLatin1StringView("running")) {
        return VlmStatus::Running;
    }
    if (trimmed == QLatin1StringView("completed")) {
        return VlmStatus::Completed;
    }
    if (trimmed == QLatin1StringView("failed")) {
        return VlmStatus::Failed;
    }
    if (trimmed == QLatin1StringView("unavailable")) {
        return VlmStatus::Unavailable;
    }
    return std::nullopt;
}

struct SarTarget {
    std::uint32_t target_id{0};
    double lat_deg{0.0};
    double lon_deg{0.0};
    double best_confidence{0.0};
    int observation_count{0};
    OperatorStatus operator_status{OperatorStatus::Pending};
    QString operator_note;
    QString best_event_uuid;
    VlmStatus vlm_status{VlmStatus::NotRun};
    sar::msg::VlmAssessment vlm_assessment{};
    bool has_vlm_assessment{false};
    qint64 created_ms{0};
    qint64 updated_ms{0};
};

struct SarDetectionRecord {
    QString event_uuid;
    std::uint32_t target_id{0};
    qint64 session_id{0};
    std::uint32_t track_id{0};
    qint64 ts_capture_ms{0};
    qint64 ts_send_ms{0};
    qint64 gcs_rx_ms{0};
    qint64 latency_ms{0};
    double vehicle_lat{0.0};
    double vehicle_lon{0.0};
    double rel_alt_m{0.0};
    double yaw_deg{0.0};
    double roll_deg{0.0};
    double pitch_deg{0.0};
    double target_lat{0.0};
    double target_lon{0.0};
    QString geo_source;
    sar::geo::CameraMount camera_mount{};
    double confidence{0.0};
    sar::geo::NormalizedBbox bbox_norm{};
    sar::geo::ProjectionMode geo_mode{sar::geo::ProjectionMode::AttitudeCompensated};
    QString model_name;
    QString payload_sha256;
    QString image_path;
    bool is_duplicate_cluster{false};
};

struct GroundTruthPoint {
    qint64 gt_id{0};
    QString label;
    double lat_deg{0.0};
    double lon_deg{0.0};
    QString notes;
    qint64 created_ms{0};
};

struct SarExperimentMetrics {
    int total_detections{0};
    int total_targets{0};
    int confirmed_targets{0};
    int false_positive_targets{0};
    int pending_targets{0};
    int duplicate_clusters{0};
    double duplicate_pin_ratio_pct{0.0};
    double mean_latency_ms{0.0};
    double max_latency_ms{0.0};
    double mean_pi_fps{0.0};
    int gt_matched_count{0};
    double mean_pos_error_m{0.0};
    double stddev_pos_error_m{0.0};
    double max_pos_error_m{0.0};
};

struct SarIngestionResult {
    sar::msg::DetectionAck ack{};
    bool target_created{false};
    bool target_updated{false};
    std::uint32_t target_id{0};
    QString saved_image_path;
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::OperatorStatus)
Q_DECLARE_METATYPE(sar::gcs::VlmStatus)
Q_DECLARE_METATYPE(sar::gcs::SarTarget)
Q_DECLARE_METATYPE(sar::gcs::SarDetectionRecord)
Q_DECLARE_METATYPE(sar::msg::PiHealth)
