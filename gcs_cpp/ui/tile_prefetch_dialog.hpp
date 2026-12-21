#pragma once

#include <optional>

#include <QDialog>
#include <QList>
#include <QPointer>

#include "core/map/tile_cache.hpp"

class QComboBox;
class QDoubleSpinBox;
class QHideEvent;
class QLabel;
class QProgressBar;
class QPushButton;
class QRadioButton;
class QShowEvent;
class QSpinBox;
class QTimer;

namespace sar::gcs {

/// Dialog for computing and downloading offline map tiles into TileCache.
class TilePrefetchDialog final : public QDialog {
    Q_OBJECT

public:
    static constexpr int kMaxPrefetchTiles = 10000;

    explicit TilePrefetchDialog(TileCache* cache,
                                TileProvider current_provider,
                                double min_lat,
                                double min_lon,
                                double max_lat,
                                double max_lon,
                                int current_zoom,
                                QWidget* parent = nullptr);
    ~TilePrefetchDialog() override;

    [[nodiscard]] QList<TileCoord> plannedTiles() const;
    void refreshAvailability();

public slots:
    void reject() override;

protected:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    void resolveActiveBounds(double& out_min_lat,
                             double& out_min_lon,
                             double& out_max_lat,
                             double& out_max_lon) const;
    [[nodiscard]] qint64 estimateTileCount() const;
    void updateEstimateAndButtons();
    void setInputsEnabled(bool enabled);
    void startPrefetch();
    void cancelPrefetchIfActive();

    void onPrefetchProgress(int done, int total);
    void onPrefetchFinished(int succeeded, int failed);

    QPointer<TileCache> cache_;
    double visible_min_lat_{0.0};
    double visible_min_lon_{0.0};
    double visible_max_lat_{0.0};
    double visible_max_lon_{0.0};
    bool prefetch_active_{false};
    std::optional<bool> last_strict_offline_;
    std::optional<bool> last_over_limit_;

    QLabel* offline_banner_{nullptr};
    QComboBox* provider_combo_{nullptr};
    QRadioButton* visible_area_radio_{nullptr};
    QRadioButton* home_radius_radio_{nullptr};
    QDoubleSpinBox* radius_km_spin_{nullptr};
    QSpinBox* min_zoom_spin_{nullptr};
    QSpinBox* max_zoom_spin_{nullptr};
    QLabel* estimate_label_{nullptr};
    QProgressBar* progress_bar_{nullptr};
    QLabel* status_label_{nullptr};
    QPushButton* start_button_{nullptr};
    QPushButton* close_cancel_button_{nullptr};
    QTimer* offline_poll_timer_{nullptr};
};

} // namespace sar::gcs
