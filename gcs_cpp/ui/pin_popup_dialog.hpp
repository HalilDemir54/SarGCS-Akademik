#pragma once

#include <cstdint>

#include <QDialog>
#include <QList>
#include <QPixmap>
#include <QString>

#include "core/sar/sar_types.hpp"

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QResizeEvent;

namespace sar::gcs {

/// Two-column monochrome inspection dialog for a deduplicated SAR target pin:
/// full JPEG with bbox_norm, GCS-cropped ROI zoom (+35% context margin),
/// observation switcher, telemetry metadata, operator verification, and Phase 3 VLM slot.
class PinPopupDialog final : public QDialog {
    Q_OBJECT

public:
    explicit PinPopupDialog(QWidget* parent = nullptr);

    void setTarget(const SarTarget& target, const QList<SarDetectionRecord>& detections);
    void setVlmAvailable(bool available);

    [[nodiscard]] std::uint32_t targetId() const noexcept;
    [[nodiscard]] QString activeEventUuid() const;
    [[nodiscard]] QPixmap fullImagePixmap() const;
    [[nodiscard]] QPixmap roiImagePixmap() const;

signals:
    void operatorStatusSubmitted(std::uint32_t target_id,
                                 sar::gcs::OperatorStatus status,
                                 const QString& note);
    void focusMapRequested(double lat_deg, double lon_deg);
    void vlmAnalysisRequested(const QString& event_uuid);
    void triageOverrideSubmitted(std::uint32_t target_id, const QString& triage_code);

protected:
    void resizeEvent(QResizeEvent* event) override;

private:
    void updateTargetSection();
    void updateSelectedObservation();
    void renderDetectionImages(const SarDetectionRecord* det);
    void updateOperatorBadge(OperatorStatus status);
    void updateVlmSection();
    void submitOperatorStatus(OperatorStatus status);

    SarTarget target_{};
    QList<SarDetectionRecord> detections_;
    bool has_target_{false};

    QPixmap full_pixmap_;
    QPixmap roi_pixmap_;

    // Left column — Visual inspection
    QComboBox* observation_combo_{nullptr};
    QLabel* full_image_label_{nullptr};
    QLabel* roi_image_label_{nullptr};

    // Right column — Location & telemetry card
    QLabel* target_title_label_{nullptr};
    QLabel* operator_status_badge_{nullptr};
    QLabel* coords_label_{nullptr};
    QPushButton* copy_coords_button_{nullptr};
    QLabel* geo_source_label_{nullptr};
    QLabel* latency_label_{nullptr};
    QLabel* model_label_{nullptr};
    QLabel* vehicle_pose_label_{nullptr};
    QLabel* camera_mount_label_{nullptr};

    // Right column — Operator verification
    QLineEdit* note_edit_{nullptr};
    QPushButton* confirm_button_{nullptr};
    QPushButton* false_positive_button_{nullptr};
    QPushButton* pending_button_{nullptr};
    QPushButton* focus_map_button_{nullptr};

    // Right column — Gemma 4 E4B Decision Support (Phase 3 slot)
    QLabel* vlm_status_badge_{nullptr};
    QLabel* vlm_triage_badge_{nullptr};
    QLabel* vlm_position_value_{nullptr};
    QLabel* vlm_movement_value_{nullptr};
    QLabel* vlm_injury_value_{nullptr};
    QLabel* vlm_environment_value_{nullptr};
    QLabel* vlm_risk_value_{nullptr};
    QLabel* vlm_summary_value_{nullptr};
    QLabel* vlm_disclaimer_label_{nullptr};
    QPushButton* request_vlm_button_{nullptr};
    QComboBox* triage_override_combo_{nullptr};
    QPushButton* apply_triage_button_{nullptr};
};

} // namespace sar::gcs
