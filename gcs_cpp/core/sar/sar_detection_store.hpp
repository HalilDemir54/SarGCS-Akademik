#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include <QByteArray>
#include <QList>
#include <QObject>
#include <QSqlDatabase>
#include <QString>

#include "core/sar/sar_types.hpp"
#include "sar_protocol/geo.hpp"
#include "sar_protocol/types.hpp"

namespace sar::gcs {

/// SQLite WAL store for SAR detections, deduplicated target pins,
/// Ground-Truth checkpoints, Pi 5 health history, and KPI CSV export.
class SarDetectionStore final : public QObject {
    Q_OBJECT

public:
    explicit SarDetectionStore(
        QString db_path = QStringLiteral("data/sessions/sar_detections.sqlite"),
        QString captures_dir = QStringLiteral("data/captures"),
        QObject* parent = nullptr);
    ~SarDetectionStore() override;

    [[nodiscard]] bool open();
    void close();
    [[nodiscard]] bool isOpen() const noexcept;

    [[nodiscard]] bool setDeduplicationRadiusMeters(double radius_m);
    [[nodiscard]] double deduplicationRadiusMeters() const noexcept;

    void setClockOffsetMs(std::optional<qint64> offset_ms) noexcept;
    [[nodiscard]] std::optional<qint64> clockOffsetMs() const noexcept;

    [[nodiscard]] SarIngestionResult ingestDetection(const sar::msg::DetectionEvent& event,
                                                     const QByteArray& jpeg_bytes,
                                                     qint64 gcs_rx_ms,
                                                     qint64 session_id = 0);

    [[nodiscard]] bool updateOperatorStatus(std::uint32_t target_id,
                                            OperatorStatus status,
                                            const QString& note = QString());

    [[nodiscard]] bool updateTargetVlmResult(
        std::uint32_t target_id,
        VlmStatus status,
        const std::optional<sar::msg::VlmAssessment>& assessment = std::nullopt);

    void logPiHealth(const sar::msg::PiHealth& health, qint64 gcs_rx_ms);

    [[nodiscard]] QList<SarTarget> targets() const;
    [[nodiscard]] std::optional<SarTarget> targetById(std::uint32_t target_id) const;
    [[nodiscard]] QList<SarDetectionRecord> detectionsForTarget(std::uint32_t target_id) const;
    [[nodiscard]] std::optional<SarDetectionRecord> detectionByUuid(const QString& event_uuid) const;
    [[nodiscard]] QList<SarDetectionRecord> allDetections() const;
    [[nodiscard]] std::optional<sar::msg::PiHealth> latestPiHealth() const;
    [[nodiscard]] QList<sar::msg::PiHealth> piHealthHistory() const;

    qint64 addGroundTruth(const QString& label,
                          double lat_deg,
                          double lon_deg,
                          const QString& notes = QString());
    bool removeGroundTruth(qint64 gt_id);
    [[nodiscard]] QList<GroundTruthPoint> groundTruthPoints() const;

    [[nodiscard]] SarExperimentMetrics computeMetrics() const;
    [[nodiscard]] bool exportExperimentCsvBundle(const QString& output_dir,
                                                 QString* error_out = nullptr) const;

    [[nodiscard]] static QString escapeCsvField(const QString& value,
                                                bool sanitize_formula = true);

signals:
    void targetAdded(const sar::gcs::SarTarget& target);
    void targetUpdated(const sar::gcs::SarTarget& target);
    void detectionAdded(const sar::gcs::SarDetectionRecord& detection);
    void piHealthLogged(const sar::msg::PiHealth& health);
    void groundTruthChanged();

private:
    [[nodiscard]] bool createSchema();
    [[nodiscard]] bool reseedFromDb();

    QString db_path_;
    QString captures_dir_;
    QString conn_name_;
    QSqlDatabase db_;
    bool is_open_{false};

    double dedup_radius_m_{5.0};
    std::optional<qint64> clock_offset_ms_;

    std::uint32_t next_target_id_{1};
    std::vector<sar::geo::RegisteredTarget> clustered_targets_;
};

} // namespace sar::gcs
