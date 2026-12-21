#pragma once

#include <cstdint>

#include <QByteArray>
#include <QMetaType>
#include <QString>

#include "sar_protocol/types.hpp"

namespace sar::gcs {

enum class VlmServerState : std::uint8_t {
    Stopped = 0,
    Starting = 1,
    Ready = 2,
    Unavailable = 3,
    Error = 4,
};

struct VlmConfig {
    QString server_binary_path;
    QString model_path;
    QString mmproj_path;
    QString host{QStringLiteral("127.0.0.1")};
    std::uint16_t port{18080};
    int ctx_size{2048};
    int gpu_layers{0}; // Conservative default for 2 GB VRAM laptops; auto-overridable
    int request_timeout_ms{90000};
    int roi_max_dim_px{512};
    double roi_margin_ratio{0.40};
};

struct VlmRequest {
    std::uint32_t target_id{0};
    QString event_uuid;
    QByteArray full_jpeg_bytes;
    sar::geo::NormalizedBbox bbox_norm{};
};

struct VlmJobResult {
    std::uint32_t target_id{0};
    QString event_uuid;
    bool success{false};
    qint64 latency_ms{0};
    sar::msg::VlmAssessment assessment{};
    QString error_message;
};

[[nodiscard]] inline QString vlmServerStateLabel(VlmServerState state) {
    switch (state) {
        case VlmServerState::Stopped:     return QStringLiteral("DURDURULDU");
        case VlmServerState::Starting:    return QStringLiteral("BAŞLATILIYOR");
        case VlmServerState::Ready:       return QStringLiteral("HAZIR (Gemma 4)");
        case VlmServerState::Unavailable: return QStringLiteral("DEVRE DIŞI (Model Yok)");
        case VlmServerState::Error:       return QStringLiteral("HATA (B Planı Aktif)");
    }
    return QStringLiteral("BİLİNMİYOR");
}

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::VlmServerState)
Q_DECLARE_METATYPE(sar::gcs::VlmJobResult)
