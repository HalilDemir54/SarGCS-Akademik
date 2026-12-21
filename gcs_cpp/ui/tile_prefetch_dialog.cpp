#include "ui/tile_prefetch_dialog.hpp"

#include <algorithm>
#include <cmath>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHideEvent>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QRadioButton>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

#include "sar_protocol/geo.hpp"
#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

constexpr double kFallbackHalfSpanDeg = 0.005;

} // namespace

TilePrefetchDialog::TilePrefetchDialog(TileCache* cache,
                                       TileProvider current_provider,
                                       double min_lat,
                                       double min_lon,
                                       double max_lat,
                                       double max_lon,
                                       int current_zoom,
                                       QWidget* parent)
    : QDialog(parent)
    , cache_(cache) {
    setWindowTitle(QStringLiteral("Çevrimdışı Harita Alanı İndir"));
    setMinimumWidth(450);

    if (std::isfinite(min_lat) && std::isfinite(max_lat) &&
        std::isfinite(min_lon) && std::isfinite(max_lon)) {
        visible_min_lat_ = std::min(min_lat, max_lat);
        visible_max_lat_ = std::max(min_lat, max_lat);
        visible_min_lon_ = std::min(min_lon, max_lon);
        visible_max_lon_ = std::max(min_lon, max_lon);
    } else {
        visible_min_lat_ = TileCache::kDefaultHomeLat - kFallbackHalfSpanDeg;
        visible_max_lat_ = TileCache::kDefaultHomeLat + kFallbackHalfSpanDeg;
        visible_min_lon_ = TileCache::kDefaultHomeLon - kFallbackHalfSpanDeg;
        visible_max_lon_ = TileCache::kDefaultHomeLon + kFallbackHalfSpanDeg;
    }

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(12, 12, 12, 12);
    root->setSpacing(10);

    offline_banner_ = new QLabel(
        QStringLiteral("Katı Çevrimdışı Mod etkin — indirme yapılamaz."), this);
    offline_banner_->setObjectName(QStringLiteral("strictOfflineBanner"));
    offline_banner_->setProperty("badge", QStringLiteral("warning"));
    offline_banner_->setWordWrap(true);
    root->addWidget(offline_banner_);

    auto* form_card = new QFrame(this);
    form_card->setProperty("card", true);
    auto* form = new QFormLayout(form_card);
    form->setContentsMargins(10, 10, 10, 10);
    form->setSpacing(8);

    provider_combo_ = new QComboBox(form_card);
    provider_combo_->setObjectName(QStringLiteral("providerCombo"));
    provider_combo_->addItem(TileCache::providerName(TileProvider::EsriSatellite),
                             QVariant::fromValue(TileProvider::EsriSatellite));
    provider_combo_->addItem(TileCache::providerName(TileProvider::OpenStreetMap),
                             QVariant::fromValue(TileProvider::OpenStreetMap));
    provider_combo_->addItem(TileCache::providerName(TileProvider::OpenTopoMap),
                             QVariant::fromValue(TileProvider::OpenTopoMap));
    for (int i = 0; i < provider_combo_->count(); ++i) {
        if (provider_combo_->itemData(i).value<TileProvider>() == current_provider) {
            provider_combo_->setCurrentIndex(i);
            break;
        }
    }
    form->addRow(QStringLiteral("Harita Katmanı:"), provider_combo_);

    auto* area_box = new QVBoxLayout();
    area_box->setSpacing(4);
    visible_area_radio_ = new QRadioButton(QStringLiteral("Görünür Harita Alanı"), form_card);
    visible_area_radio_->setObjectName(QStringLiteral("visibleAreaRadio"));
    visible_area_radio_->setChecked(true);

    auto* home_row = new QHBoxLayout();
    home_row->setSpacing(6);
    home_radius_radio_ =
        new QRadioButton(QStringLiteral("Başlangıç Merkezi Çevresi (Yarıçap km)"), form_card);
    home_radius_radio_->setObjectName(QStringLiteral("homeRadiusRadio"));

    radius_km_spin_ = new QDoubleSpinBox(form_card);
    radius_km_spin_->setObjectName(QStringLiteral("radiusKmSpin"));
    radius_km_spin_->setRange(0.5, 10.0);
    radius_km_spin_->setSingleStep(0.5);
    radius_km_spin_->setDecimals(1);
    radius_km_spin_->setValue(1.5);
    radius_km_spin_->setSuffix(QStringLiteral(" km"));
    radius_km_spin_->setEnabled(false);

    home_row->addWidget(home_radius_radio_);
    home_row->addWidget(radius_km_spin_);
    area_box->addWidget(visible_area_radio_);
    area_box->addLayout(home_row);
    form->addRow(QStringLiteral("İndirme Alanı:"), area_box);

    const int clamped_z = std::clamp(current_zoom, TileCache::kMinZoom, TileCache::kMaxZoom);
    const int def_min_z = std::max(TileCache::kMinZoom, clamped_z - 1);
    const int def_max_z = std::max(def_min_z, std::min(18, clamped_z + 1));

    auto* zoom_row = new QHBoxLayout();
    zoom_row->setSpacing(8);
    min_zoom_spin_ = new QSpinBox(form_card);
    min_zoom_spin_->setObjectName(QStringLiteral("minZoomSpin"));
    min_zoom_spin_->setRange(TileCache::kMinZoom, TileCache::kMaxZoom);
    min_zoom_spin_->setValue(def_min_z);

    max_zoom_spin_ = new QSpinBox(form_card);
    max_zoom_spin_->setObjectName(QStringLiteral("maxZoomSpin"));
    max_zoom_spin_->setRange(TileCache::kMinZoom, TileCache::kMaxZoom);
    max_zoom_spin_->setValue(def_max_z);

    zoom_row->addWidget(new QLabel(QStringLiteral("Min:"), form_card));
    zoom_row->addWidget(min_zoom_spin_);
    zoom_row->addWidget(new QLabel(QStringLiteral("Maks:"), form_card));
    zoom_row->addWidget(max_zoom_spin_);
    zoom_row->addStretch(1);
    form->addRow(QStringLiteral("Zoom Aralığı:"), zoom_row);

    estimate_label_ = new QLabel(form_card);
    estimate_label_->setObjectName(QStringLiteral("tileEstimateLabel"));
    estimate_label_->setProperty("tabular", true);
    estimate_label_->setWordWrap(true);
    form->addRow(QStringLiteral("Tahmin:"), estimate_label_);

    root->addWidget(form_card);

    progress_bar_ = new QProgressBar(this);
    progress_bar_->setObjectName(QStringLiteral("prefetchProgressBar"));
    progress_bar_->setRange(0, 100);
    progress_bar_->setValue(0);
    root->addWidget(progress_bar_);

    status_label_ = new QLabel(QStringLiteral("Hazır"), this);
    status_label_->setObjectName(QStringLiteral("statusLabel"));
    status_label_->setProperty("muted", true);
    root->addWidget(status_label_);

    auto* btn_row = new QHBoxLayout();
    btn_row->addStretch(1);
    start_button_ = new QPushButton(QStringLiteral("İndirmeyi Başlat"), this);
    start_button_->setObjectName(QStringLiteral("startPrefetchButton"));
    start_button_->setProperty("role", QStringLiteral("primary"));

    close_cancel_button_ = new QPushButton(QStringLiteral("Kapat / İptal"), this);
    close_cancel_button_->setObjectName(QStringLiteral("closeCancelButton"));

    btn_row->addWidget(start_button_);
    btn_row->addWidget(close_cancel_button_);
    root->addLayout(btn_row);

    offline_poll_timer_ = new QTimer(this);
    offline_poll_timer_->setInterval(200);
    connect(offline_poll_timer_, &QTimer::timeout, this, &TilePrefetchDialog::refreshAvailability);

    connect(visible_area_radio_, &QRadioButton::toggled, this, [this](bool) {
        radius_km_spin_->setEnabled(home_radius_radio_->isChecked() && !prefetch_active_);
        updateEstimateAndButtons();
    });
    connect(home_radius_radio_, &QRadioButton::toggled, this, [this](bool checked) {
        radius_km_spin_->setEnabled(checked && !prefetch_active_);
        updateEstimateAndButtons();
    });
    connect(radius_km_spin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
            [this](double) { updateEstimateAndButtons(); });
    connect(provider_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
            [this](int) { updateEstimateAndButtons(); });

    connect(min_zoom_spin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int val) {
        if (val > max_zoom_spin_->value()) {
            const QSignalBlocker blocker(max_zoom_spin_);
            max_zoom_spin_->setValue(val);
        }
        updateEstimateAndButtons();
    });
    connect(max_zoom_spin_, qOverload<int>(&QSpinBox::valueChanged), this, [this](int val) {
        if (val < min_zoom_spin_->value()) {
            const QSignalBlocker blocker(min_zoom_spin_);
            min_zoom_spin_->setValue(val);
        }
        updateEstimateAndButtons();
    });

    connect(start_button_, &QPushButton::clicked, this, &TilePrefetchDialog::startPrefetch);
    connect(close_cancel_button_, &QPushButton::clicked, this, &TilePrefetchDialog::reject);

    if (cache_ != nullptr) {
        connect(cache_, &TileCache::prefetchProgress,
                this, &TilePrefetchDialog::onPrefetchProgress);
        connect(cache_, &TileCache::prefetchFinished,
                this, &TilePrefetchDialog::onPrefetchFinished);
    }

    updateEstimateAndButtons();
}

TilePrefetchDialog::~TilePrefetchDialog() {
    cancelPrefetchIfActive();
}

QList<TileCoord> TilePrefetchDialog::plannedTiles() const {
    if (estimateTileCount() > kMaxPrefetchTiles) {
        return {};
    }

    double min_lat = 0.0;
    double min_lon = 0.0;
    double max_lat = 0.0;
    double max_lon = 0.0;
    resolveActiveBounds(min_lat, min_lon, max_lat, max_lon);

    const int z_min = std::clamp(min_zoom_spin_->value(), TileCache::kMinZoom, TileCache::kMaxZoom);
    const int z_max = std::clamp(max_zoom_spin_->value(), z_min, TileCache::kMaxZoom);

    QList<TileCoord> result;
    for (int z = z_min; z <= z_max; ++z) {
        const QList<TileCoord> level_tiles =
            TileCache::tilesForBounds(min_lat, min_lon, max_lat, max_lon, z);
        if (result.size() + level_tiles.size() > kMaxPrefetchTiles) {
            return {};
        }
        result.append(level_tiles);
    }
    return result;
}

void TilePrefetchDialog::refreshAvailability() {
    const bool strict_offline = (cache_ == nullptr) || cache_->isStrictOffline();
    const qint64 estimated = estimateTileCount();
    const bool over_limit = estimated > kMaxPrefetchTiles;

    if (last_strict_offline_.has_value() && *last_strict_offline_ == strict_offline &&
        last_over_limit_.has_value() && *last_over_limit_ == over_limit) {
        return;
    }

    updateEstimateAndButtons();
}

void TilePrefetchDialog::reject() {
    cancelPrefetchIfActive();
    QDialog::reject();
}

void TilePrefetchDialog::showEvent(QShowEvent* event) {
    QDialog::showEvent(event);
    refreshAvailability();
    if (offline_poll_timer_ != nullptr && !offline_poll_timer_->isActive()) {
        offline_poll_timer_->start();
    }
}

void TilePrefetchDialog::hideEvent(QHideEvent* event) {
    if (offline_poll_timer_ != nullptr && offline_poll_timer_->isActive()) {
        offline_poll_timer_->stop();
    }
    QDialog::hideEvent(event);
}

void TilePrefetchDialog::resolveActiveBounds(double& out_min_lat,
                                             double& out_min_lon,
                                             double& out_max_lat,
                                             double& out_max_lon) const {
    if (home_radius_radio_ != nullptr && home_radius_radio_->isChecked()) {
        const double radius_m = radius_km_spin_->value() * 1000.0;
        const sar::geo::GeoPoint origin{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon};
        const auto sw = sar::geo::offsetMetersToGeo(origin, -radius_m, -radius_m);
        const auto ne = sar::geo::offsetMetersToGeo(origin, radius_m, radius_m);
        if (sw.ok() && ne.ok()) {
            out_min_lat = std::min(sw.value->lat_deg, ne.value->lat_deg);
            out_max_lat = std::max(sw.value->lat_deg, ne.value->lat_deg);
            out_min_lon = std::min(sw.value->lon_deg, ne.value->lon_deg);
            out_max_lon = std::max(sw.value->lon_deg, ne.value->lon_deg);
            return;
        }
    }

    out_min_lat = visible_min_lat_;
    out_min_lon = visible_min_lon_;
    out_max_lat = visible_max_lat_;
    out_max_lon = visible_max_lon_;
}

qint64 TilePrefetchDialog::estimateTileCount() const {
    double min_lat = 0.0;
    double min_lon = 0.0;
    double max_lat = 0.0;
    double max_lon = 0.0;
    resolveActiveBounds(min_lat, min_lon, max_lat, max_lon);

    const int z_min = std::clamp(min_zoom_spin_->value(), TileCache::kMinZoom, TileCache::kMaxZoom);
    const int z_max = std::clamp(max_zoom_spin_->value(), z_min, TileCache::kMaxZoom);

    qint64 total = 0;
    for (int z = z_min; z <= z_max; ++z) {
        const TileCoord top_left = TileCache::latLonToTile(max_lat, min_lon, z);
        const TileCoord bottom_right = TileCache::latLonToTile(min_lat, max_lon, z);
        const qint64 cols = static_cast<qint64>(std::abs(bottom_right.x - top_left.x)) + 1;
        const qint64 rows = static_cast<qint64>(std::abs(bottom_right.y - top_left.y)) + 1;
        total += cols * rows;
        if (total > kMaxPrefetchTiles) {
            return total;
        }
    }
    return total;
}

void TilePrefetchDialog::updateEstimateAndButtons() {
    const qint64 estimated = estimateTileCount();
    const bool over_limit = estimated > kMaxPrefetchTiles;
    const bool strict_offline = (cache_ == nullptr) || cache_->isStrictOffline();

    if (strict_offline && prefetch_active_) {
        prefetch_active_ = false;
        setInputsEnabled(true);
        status_label_->setText(QStringLiteral("Katı çevrimdışı mod nedeniyle durduruldu."));
    }

    if (!last_over_limit_.has_value() || *last_over_limit_ != over_limit) {
        estimate_label_->setStyleSheet(
            over_limit
                ? QStringLiteral("color: %1; font-weight: 600;").arg(QString::fromLatin1(kBadgeRed))
                : QString());
    }

    if (over_limit) {
        estimate_label_->setText(
            QStringLiteral("Tahmini Karo: >%1 (Üst sınır %1 aşıldı — alanı/zoom'u daraltın)")
                .arg(kMaxPrefetchTiles));
    } else {
        estimate_label_->setText(QStringLiteral("Tahmini Karo: %1").arg(estimated));
    }

    offline_banner_->setVisible(strict_offline);
    const bool can_start = !prefetch_active_ && !strict_offline && !over_limit && (estimated > 0);
    start_button_->setEnabled(can_start);

    last_strict_offline_ = strict_offline;
    last_over_limit_ = over_limit;
}

void TilePrefetchDialog::setInputsEnabled(bool enabled) {
    provider_combo_->setEnabled(enabled);
    visible_area_radio_->setEnabled(enabled);
    home_radius_radio_->setEnabled(enabled);
    radius_km_spin_->setEnabled(enabled && home_radius_radio_->isChecked());
    min_zoom_spin_->setEnabled(enabled);
    max_zoom_spin_->setEnabled(enabled);
}

void TilePrefetchDialog::startPrefetch() {
    if (cache_ == nullptr || cache_->isStrictOffline()) {
        updateEstimateAndButtons();
        return;
    }

    const QList<TileCoord> coords = plannedTiles();
    if (coords.isEmpty()) {
        updateEstimateAndButtons();
        return;
    }

    const TileProvider selected_provider = provider_combo_->currentData().value<TileProvider>();

    prefetch_active_ = true;
    setInputsEnabled(false);
    start_button_->setEnabled(false);
    progress_bar_->setRange(0, static_cast<int>(coords.size()));
    progress_bar_->setValue(0);
    status_label_->setText(QStringLiteral("İndirme başlatılıyor (%1 karo)...").arg(coords.size()));

    const int queued = cache_->prefetchTiles(selected_provider, coords);
    if (prefetch_active_ && queued > 0) {
        progress_bar_->setRange(0, queued);
        progress_bar_->setValue(0);
        status_label_->setText(QStringLiteral("İndiriliyor: 0 / %1").arg(queued));
    }
}

void TilePrefetchDialog::cancelPrefetchIfActive() {
    if (!prefetch_active_) {
        return;
    }
    prefetch_active_ = false;
    if (cache_ != nullptr) {
        cache_->cancelPrefetch();
    }
    setInputsEnabled(true);
    status_label_->setText(QStringLiteral("İptal edildi"));
    updateEstimateAndButtons();
}

void TilePrefetchDialog::onPrefetchProgress(int done, int total) {
    if (!prefetch_active_) {
        return;
    }
    if (total > 0) {
        progress_bar_->setRange(0, total);
        progress_bar_->setValue(done);
        status_label_->setText(QStringLiteral("İndiriliyor: %1 / %2").arg(done).arg(total));
    }
}

void TilePrefetchDialog::onPrefetchFinished(int succeeded, int failed) {
    if (!prefetch_active_) {
        return;
    }
    prefetch_active_ = false;
    setInputsEnabled(true);

    if (succeeded == 0 && failed == 0) {
        progress_bar_->setRange(0, 1);
        progress_bar_->setValue(1);
        status_label_->setText(QStringLiteral("Tüm karolar zaten önbellekte."));
    } else {
        status_label_->setText(
            QStringLiteral("Tamamlandı: %1 başarılı, %2 başarısız").arg(succeeded).arg(failed));
    }
    updateEstimateAndButtons();
}

} // namespace sar::gcs
