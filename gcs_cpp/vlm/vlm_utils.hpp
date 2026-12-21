#pragma once

#include <optional>

#include <QByteArray>
#include <QString>
#include <QStringList>

#include "sar_protocol/types.hpp"
#include "vlm/vlm_types.hpp"

namespace sar::gcs {

/// Discovers llama-server.exe, Gemma 4 E4B GGUF model, and mmproj GGUF
/// across turnkey deployment paths (runtime/llama, models/gemma4-e4b) and dev paths.
[[nodiscard]] VlmConfig discoverVlmConfig(const QStringList& search_roots);

/// Crops a context-padded ROI around bbox_norm from a full-frame JPEG and scales
/// its longest side down to max_dim_px for fast local VLM inference (<= 30 s KPI).
[[nodiscard]] std::optional<QByteArray> cropRoiToJpeg(
    const QByteArray& full_jpeg_bytes,
    const sar::geo::NormalizedBbox& bbox_norm,
    double margin_ratio = 0.40,
    int max_dim_px = 512,
    int jpeg_quality = 85);

/// Builds an OpenAI-compatible multimodal /v1/chat/completions JSON body with
/// a fixed Turkish SAR decision-support schema (non-diagnostic disclaimer enforced).
[[nodiscard]] QByteArray buildVlmChatRequestJson(
    const QByteArray& roi_jpeg_bytes,
    const QString& model_alias = QStringLiteral("gemma-4-e4b"));

/// Parses /v1/chat/completions JSON (including markdown-fenced JSON content)
/// into a validated sar::msg::VlmAssessment with tibbi_tani_degildir = true.
[[nodiscard]] std::optional<sar::msg::VlmAssessment> parseVlmChatResponse(
    const QByteArray& http_body,
    QString* error_out = nullptr);

} // namespace sar::gcs
