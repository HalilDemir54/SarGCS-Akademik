#pragma once

#include <cstdint>
#include <optional>

#include <QObject>
#include <QPointF>
#include <QPointer>

#include "ui/offline_map_widget.hpp"

class QPainter;

namespace sar::gcs {

class SarDetectionStore;

/// Map overlay rendering deduplicated SAR target pins, operator states,
/// Ground-Truth crosshairs, dashed Haversine error lines, and 1-shot GT picking.
class DetectionPinOverlay final : public QObject, public IMapOverlay {
    Q_OBJECT

public:
    static constexpr double kHitRadiusPx = 18.0;

    explicit DetectionPinOverlay(SarDetectionStore* store,
                                 OfflineMapWidget* map_widget = nullptr,
                                 QObject* parent = nullptr);

    void setMapWidget(OfflineMapWidget* map_widget) noexcept;

    void setSelectedTargetId(std::optional<std::uint32_t> target_id);
    [[nodiscard]] std::optional<std::uint32_t> selectedTargetId() const noexcept;

    void setHideFalsePositives(bool hide);
    [[nodiscard]] bool hideFalsePositives() const noexcept;

    void setShowGroundTruthErrors(bool show);
    [[nodiscard]] bool showGroundTruthErrors() const noexcept;

    void setGtPickMode(bool enabled);
    [[nodiscard]] bool isGtPickMode() const noexcept;

    void paint(QPainter& painter, const MapProjection& proj) override;
    bool handleClick(const QPointF& screen_pos, const sar::geo::GeoPoint& geo_pos) override;

signals:
    void targetClicked(std::uint32_t target_id);
    void gtLocationPicked(double lat_deg, double lon_deg);
    void gtPickModeChanged(bool enabled);
    void overlayChanged();

private:
    void triggerRefresh();
    void updateMapCursor();

    QPointer<SarDetectionStore> store_;
    QPointer<OfflineMapWidget> map_widget_;
    MapProjection last_proj_{};

    std::optional<std::uint32_t> selected_target_id_;
    bool hide_false_positives_{false};
    bool show_gt_errors_{true};
    bool gt_pick_mode_{false};
};

} // namespace sar::gcs
