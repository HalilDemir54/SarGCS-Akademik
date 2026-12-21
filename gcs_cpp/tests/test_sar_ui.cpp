#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <QAbstractSocket>
#include <QApplication>
#include <QBuffer>
#include <QCheckBox>
#include <QClipboard>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QHostAddress>
#include <QImage>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalSpy>
#include <QSpinBox>
#include <QTabBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTest>

#include "core/map/tile_cache.hpp"
#include "core/sar/sar_bridge_server.hpp"
#include "core/sar/sar_detection_store.hpp"
#include "core/sar/sar_types.hpp"
#include "sar_protocol/framing.hpp"
#include "sar_protocol/geo.hpp"
#include "sar_protocol/messages.hpp"
#include "ui/detection_pin_overlay.hpp"
#include "ui/offline_map_widget.hpp"
#include "ui/pin_popup_dialog.hpp"
#include "ui/sar_panel.hpp"
#include "ui/theme.hpp"

namespace {

using sar::gcs::DetectionPinOverlay;
using sar::gcs::MapProjection;
using sar::gcs::OperatorStatus;
using sar::gcs::PinPopupDialog;
using sar::gcs::SarDetectionRecord;
using sar::gcs::SarDetectionStore;
using sar::gcs::SarTarget;
using sar::gcs::TileCache;
using sar::gcs::VlmStatus;
using sar::geo::CameraMount;
using sar::geo::GeoPoint;
using sar::geo::MountFrame;
using sar::geo::NormalizedBbox;
using sar::geo::ProjectionMode;
using sar::msg::DetectionEvent;
using sar::msg::VlmAssessment;

MapProjection makeTestProjection(const GeoPoint& center, int zoom, const QSize& viewport_size) {
    const QPointF world_center = TileCache::latLonToWorldPixel(center.lat_deg, center.lon_deg, zoom);
    const double half_w = static_cast<double>(viewport_size.width()) * 0.5;
    const double half_h = static_cast<double>(viewport_size.height()) * 0.5;

    MapProjection proj;
    proj.zoom = zoom;
    proj.geoToScreen = [world_center, zoom, half_w, half_h](const GeoPoint& pt) {
        const QPointF world_pt = TileCache::latLonToWorldPixel(pt.lat_deg, pt.lon_deg, zoom);
        return QPointF(world_pt.x() - world_center.x() + half_w,
                       world_pt.y() - world_center.y() + half_h);
    };
    proj.screenToGeo = [world_center, zoom, half_w, half_h](const QPointF& pos) {
        return TileCache::worldPixelToLatLon(world_center.x() + (pos.x() - half_w),
                                             world_center.y() + (pos.y() - half_h),
                                             zoom);
    };
    return proj;
}

DetectionEvent makeEventAt(const std::string& uuid,
                           const GeoPoint& pt,
                           double confidence,
                           const NormalizedBbox& bbox,
                           const std::string& model_name = "yolo11n_sar",
                           std::uint32_t track_id = 7) {
    DetectionEvent ev{};
    ev.event_uuid = uuid;
    ev.track_id = track_id;
    ev.ts_capture_ms = 1'700'000'000'000LL;
    ev.ts_send_ms = 1'700'000'000'050LL;
    ev.vehicle_lat = pt.lat_deg;
    ev.vehicle_lon = pt.lon_deg;
    ev.rel_alt_m = 32.5;
    ev.yaw_deg = 90.0;
    ev.roll_deg = 1.5;
    ev.pitch_deg = -3.0;
    ev.target_lat = pt.lat_deg;
    ev.target_lon = pt.lon_deg;
    ev.camera_mount = CameraMount{-75.0, 2.0, 15.0, MountFrame::BodyFixed};
    ev.confidence = confidence;
    ev.bbox_norm = bbox;
    ev.geo_mode = ProjectionMode::AttitudeCompensated;
    ev.model_name = model_name;
    return ev;
}

QByteArray makeTestJpegBytes(const QColor& bg_color,
                             const QRect& highlight_rect,
                             const QColor& highlight_color) {
    QImage img(128, 96, QImage::Format_RGB32);
    img.fill(bg_color);
    {
        QPainter p(&img);
        p.fillRect(highlight_rect, highlight_color);
    }
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "JPG", 95);
    return bytes;
}

bool hasColorNear(const QImage& img, const QPoint& center, int radius_px, const QColor& target, int tol = 25) {
    const int x0 = std::max(0, center.x() - radius_px);
    const int x1 = std::min(img.width() - 1, center.x() + radius_px);
    const int y0 = std::max(0, center.y() - radius_px);
    const int y1 = std::min(img.height() - 1, center.y() + radius_px);
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const QColor c = img.pixelColor(x, y);
            if (std::abs(c.red() - target.red()) <= tol &&
                std::abs(c.green() - target.green()) <= tol &&
                std::abs(c.blue() - target.blue()) <= tol) {
                return true;
            }
        }
    }
    return false;
}

bool hasExactColorAnywhere(const QImage& img, const QColor& target, int tol = 20) {
    for (int y = 0; y < img.height(); ++y) {
        for (int x = 0; x < img.width(); ++x) {
            const QColor c = img.pixelColor(x, y);
            if (std::abs(c.red() - target.red()) <= tol &&
                std::abs(c.green() - target.green()) <= tol &&
                std::abs(c.blue() - target.blue()) <= tol) {
                return true;
            }
        }
    }
    return false;
}

TEST(SarUiTest, PinOverlayRendersStatesHitsNearestPinWithin18PxAndPicksGtOnce) {
    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    SarDetectionStore store(QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    const QSize canvas_size(400, 400);
    const GeoPoint center{TileCache::kDefaultHomeLat, TileCache::kDefaultHomeLon};
    const MapProjection proj = makeTestProjection(center, 16, canvas_size);

    const QPointF pending_px(100.0, 200.0);
    const QPointF confirmed_px(220.0, 200.0);
    const QPointF fp_px(320.0, 120.0);
    const QPointF gt_px(100.0, 140.0);

    const GeoPoint pending_geo = proj.screenToGeo(pending_px);
    const GeoPoint confirmed_geo = proj.screenToGeo(confirmed_px);
    const GeoPoint fp_geo = proj.screenToGeo(fp_px);
    const GeoPoint gt_geo = proj.screenToGeo(gt_px);

    const auto r_pending = store.ingestDetection(
        makeEventAt("ov-pending", pending_geo, 0.85, NormalizedBbox{0.4, 0.4, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'100LL);
    const auto r_confirmed = store.ingestDetection(
        makeEventAt("ov-confirmed", confirmed_geo, 0.90, NormalizedBbox{0.4, 0.4, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'200LL);
    const auto r_fp = store.ingestDetection(
        makeEventAt("ov-fp", fp_geo, 0.60, NormalizedBbox{0.4, 0.4, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'300LL);

    ASSERT_TRUE(store.updateOperatorStatus(r_confirmed.target_id, OperatorStatus::Confirmed));
    ASSERT_TRUE(store.updateOperatorStatus(r_fp.target_id, OperatorStatus::FalsePositive));
    ASSERT_GT(store.addGroundTruth(QStringLiteral("GT-1"), gt_geo.lat_deg, gt_geo.lon_deg), 0);

    DetectionPinOverlay overlay(&store);
    EXPECT_DOUBLE_EQ(DetectionPinOverlay::kHitRadiusPx, 18.0);
    EXPECT_FALSE(overlay.hideFalsePositives());
    EXPECT_TRUE(overlay.showGroundTruthErrors());
    EXPECT_FALSE(overlay.isGtPickMode());
    EXPECT_FALSE(overlay.selectedTargetId().has_value());

    QSignalSpy overlay_changed_spy(&overlay, &DetectionPinOverlay::overlayChanged);

    // Paint onto 400x400 image and verify non-blank state-coded pins & GT crosshair
    QImage canvas(canvas_size, QImage::Format_ARGB32);
    const QColor bg_color(QString::fromLatin1(sar::gcs::kBgCanvas));
    canvas.fill(bg_color);
    {
        QPainter painter(&canvas);
        overlay.paint(painter, proj);
    }

    QImage blank(canvas_size, QImage::Format_ARGB32);
    blank.fill(bg_color);
    EXPECT_NE(canvas, blank);
    EXPECT_TRUE(hasColorNear(canvas, pending_px.toPoint(), 18, QColor(QString::fromLatin1(sar::gcs::kBadgeRed))));
    EXPECT_TRUE(hasColorNear(canvas, confirmed_px.toPoint(), 18, QColor(QStringLiteral("#EAEAEA"))));
    EXPECT_TRUE(hasColorNear(canvas, fp_px.toPoint(), 18, QColor(QStringLiteral("#666666"))));
    EXPECT_TRUE(hasColorNear(canvas, gt_px.toPoint(), 12, QColor(QStringLiteral("#FFFFFF"))));

    // Store update triggers overlayChanged()
    const int before_store_updates = overlay_changed_spy.count();
    ASSERT_GT(store.addGroundTruth(QStringLiteral("GT-2"), gt_geo.lat_deg + 0.0002, gt_geo.lon_deg), 0);
    EXPECT_GT(overlay_changed_spy.count(), before_store_updates);

    // Hit testing: 15 px from Pending pin hits
    QSignalSpy clicked_spy(&overlay, &DetectionPinOverlay::targetClicked);
    const QPointF hit_15px(pending_px.x() + 12.0, pending_px.y() + 9.0); // hypot(12,9) == 15.0 <= 18.0
    EXPECT_TRUE(overlay.handleClick(hit_15px, proj.screenToGeo(hit_15px)));
    ASSERT_EQ(clicked_spy.count(), 1);
    EXPECT_EQ(clicked_spy.at(0).at(0).toUInt(), r_pending.target_id);
    EXPECT_EQ(overlay.selectedTargetId(), std::optional<std::uint32_t>{r_pending.target_id});

    // 25 px away from all pins misses
    const QPointF miss_25px(pending_px.x() + 25.0, pending_px.y());
    EXPECT_FALSE(overlay.handleClick(miss_25px, proj.screenToGeo(miss_25px)));
    EXPECT_EQ(clicked_spy.count(), 1);

    // FalsePositive pin hit-testable when visible, non-hittable when hidden
    EXPECT_TRUE(overlay.handleClick(fp_px, fp_geo));
    ASSERT_EQ(clicked_spy.count(), 2);
    EXPECT_EQ(clicked_spy.at(1).at(0).toUInt(), r_fp.target_id);

    overlay.setHideFalsePositives(true);
    EXPECT_TRUE(overlay.hideFalsePositives());
    EXPECT_FALSE(overlay.handleClick(fp_px, fp_geo));
    EXPECT_EQ(clicked_spy.count(), 2);

    // Single-shot GT pick mode intercepts click once and resets back to false
    QSignalSpy gt_picked_spy(&overlay, &DetectionPinOverlay::gtLocationPicked);
    QSignalSpy gt_mode_spy(&overlay, &DetectionPinOverlay::gtPickModeChanged);
    overlay.setGtPickMode(true);
    EXPECT_TRUE(overlay.isGtPickMode());

    const GeoPoint picked_geo{40.906123, 29.279456};
    EXPECT_TRUE(overlay.handleClick(pending_px, picked_geo));
    EXPECT_FALSE(overlay.isGtPickMode());
    ASSERT_EQ(gt_picked_spy.count(), 1);
    EXPECT_DOUBLE_EQ(gt_picked_spy.at(0).at(0).toDouble(), picked_geo.lat_deg);
    EXPECT_DOUBLE_EQ(gt_picked_spy.at(0).at(1).toDouble(), picked_geo.lon_deg);
    EXPECT_EQ(clicked_spy.count(), 2);
    ASSERT_GE(gt_mode_spy.count(), 2);
    EXPECT_TRUE(gt_mode_spy.at(0).at(0).toBool());
    EXPECT_FALSE(gt_mode_spy.at(gt_mode_spy.count() - 1).at(0).toBool());

    // Subsequent click behaves normally as pin click
    EXPECT_TRUE(overlay.handleClick(confirmed_px, confirmed_geo));
    ASSERT_EQ(clicked_spy.count(), 3);
    EXPECT_EQ(clicked_spy.at(2).at(0).toUInt(), r_confirmed.target_id);
    EXPECT_EQ(gt_picked_spy.count(), 1);

    store.close();
}

TEST(SarUiTest, PinPopupRendersBboxRoiCropMetadataOperatorVerifyAndVlmSlot) {
    ASSERT_NE(qApp, nullptr);
    sar::gcs::applyCockpitTheme(*qApp);

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    SarDetectionStore store(QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    const GeoPoint target_pt{40.905125, 29.277744};
    const auto offset_pt_res = sar::geo::offsetMetersToGeo(target_pt, 1.5, 0.5);
    ASSERT_TRUE(offset_pt_res.ok());

    const QByteArray jpg1 = makeTestJpegBytes(QColor(25, 30, 35), QRect(51, 38, 13, 19), QColor(240, 240, 240));
    const QByteArray jpg2 = makeTestJpegBytes(QColor(40, 45, 50), QRect(25, 24, 20, 24), QColor(210, 210, 210));

    DetectionEvent ev1 = makeEventAt(
        "evt-popup-001", target_pt, 0.74, NormalizedBbox{0.40, 0.40, 0.10, 0.20}, "yolo11n_sar", 7);
    DetectionEvent ev2 = makeEventAt(
        "evt-popup-002", *offset_pt_res.value, 0.92, NormalizedBbox{0.20, 0.25, 0.15, 0.25}, "yolo11s_sar", 8);

    const auto r1 = store.ingestDetection(ev1, jpg1, ev1.ts_capture_ms + 180);
    const auto r2 = store.ingestDetection(ev2, jpg2, ev2.ts_capture_ms + 95);
    ASSERT_EQ(r1.target_id, 1U);
    ASSERT_EQ(r2.target_id, 1U);

    VlmAssessment vlm{};
    vlm.pozisyon = "yatiyor";
    vlm.hareket_ipucu = "yok";
    vlm.gorunur_yaralanma = "belirsiz";
    vlm.yaralanma_notu = "net degil";
    vlm.cevre_enkaz = "moloz ve cali";
    vlm.ozet = "Acik alanda yerde hareketsiz kisi";
    vlm.tibbi_tani_degildir = true;
    ASSERT_TRUE(store.updateTargetVlmResult(1U, VlmStatus::Completed, vlm));

    const auto target_opt = store.targetById(1U);
    ASSERT_TRUE(target_opt.has_value());
    const QList<SarDetectionRecord> detections = store.detectionsForTarget(1U);
    ASSERT_EQ(detections.size(), 2);

    PinPopupDialog dialog;
    dialog.show();
    dialog.setTarget(*target_opt, detections);

    EXPECT_EQ(dialog.targetId(), 1U);
    EXPECT_EQ(dialog.activeEventUuid(), QStringLiteral("evt-popup-002"));

    const QPixmap full_pix = dialog.fullImagePixmap();
    const QPixmap roi_pix = dialog.roiImagePixmap();
    ASSERT_FALSE(full_pix.isNull());
    ASSERT_FALSE(roi_pix.isNull());
    EXPECT_NE(full_pix.toImage(), roi_pix.toImage());
    EXPECT_TRUE(hasExactColorAnywhere(full_pix.toImage(), QColor(QString::fromLatin1(sar::gcs::kBadgeRed))));
    EXPECT_TRUE(hasExactColorAnywhere(roi_pix.toImage(), QColor(QString::fromLatin1(sar::gcs::kBadgeRed))));

    auto* obs_combo = dialog.findChild<QComboBox*>(QStringLiteral("observationCombo"));
    auto* copy_btn = dialog.findChild<QPushButton*>(QStringLiteral("copyCoordsButton"));
    auto* model_lbl = dialog.findChild<QLabel*>(QStringLiteral("modelLabel"));
    auto* latency_lbl = dialog.findChild<QLabel*>(QStringLiteral("latencyLabel"));
    auto* confirm_btn = dialog.findChild<QPushButton*>(QStringLiteral("confirmButton"));
    auto* fp_btn = dialog.findChild<QPushButton*>(QStringLiteral("falsePositiveButton"));
    auto* pending_btn = dialog.findChild<QPushButton*>(QStringLiteral("pendingButton"));
    auto* note_edit = dialog.findChild<QLineEdit*>(QStringLiteral("operatorNoteEdit"));
    auto* focus_btn = dialog.findChild<QPushButton*>(QStringLiteral("focusMapButton"));
    auto* status_badge = dialog.findChild<QLabel*>(QStringLiteral("operatorStatusBadge"));
    auto* vlm_badge = dialog.findChild<QLabel*>(QStringLiteral("vlmStatusBadge"));
    auto* vlm_pos = dialog.findChild<QLabel*>(QStringLiteral("vlmPositionValue"));
    auto* vlm_mov = dialog.findChild<QLabel*>(QStringLiteral("vlmMovementValue"));
    auto* vlm_inj = dialog.findChild<QLabel*>(QStringLiteral("vlmInjuryValue"));
    auto* vlm_env = dialog.findChild<QLabel*>(QStringLiteral("vlmEnvironmentValue"));
    auto* vlm_sum = dialog.findChild<QLabel*>(QStringLiteral("vlmSummaryValue"));
    auto* vlm_disclaimer = dialog.findChild<QLabel*>(QStringLiteral("vlmDisclaimerLabel"));
    auto* vlm_req_btn = dialog.findChild<QPushButton*>(QStringLiteral("requestVlmButton"));

    ASSERT_NE(obs_combo, nullptr);
    ASSERT_NE(copy_btn, nullptr);
    ASSERT_NE(model_lbl, nullptr);
    ASSERT_NE(latency_lbl, nullptr);
    ASSERT_NE(confirm_btn, nullptr);
    ASSERT_NE(fp_btn, nullptr);
    ASSERT_NE(pending_btn, nullptr);
    ASSERT_NE(note_edit, nullptr);
    ASSERT_NE(focus_btn, nullptr);
    ASSERT_NE(status_badge, nullptr);
    ASSERT_NE(vlm_badge, nullptr);
    ASSERT_NE(vlm_pos, nullptr);
    ASSERT_NE(vlm_mov, nullptr);
    ASSERT_NE(vlm_inj, nullptr);
    ASSERT_NE(vlm_env, nullptr);
    ASSERT_NE(vlm_sum, nullptr);
    ASSERT_NE(vlm_disclaimer, nullptr);
    ASSERT_NE(vlm_req_btn, nullptr);

    EXPECT_EQ(obs_combo->count(), 2);
    EXPECT_TRUE(model_lbl->text().contains(QStringLiteral("yolo11s_sar")));
    EXPECT_TRUE(latency_lbl->text().contains(QStringLiteral("95")));

    // VLM fields & mandatory disclaimer
    EXPECT_EQ(vlm_badge->property("badge").toString(), QStringLiteral("success"));
    EXPECT_TRUE(vlm_disclaimer->text().contains(QStringLiteral("tıbbi tanı değildir")));
    EXPECT_TRUE(vlm_pos->text().contains(QStringLiteral("yatiyor")));
    EXPECT_TRUE(vlm_mov->text().contains(QStringLiteral("yok")));
    EXPECT_TRUE(vlm_inj->text().contains(QStringLiteral("belirsiz")));
    EXPECT_TRUE(vlm_env->text().contains(QStringLiteral("moloz ve cali")));
    EXPECT_TRUE(vlm_sum->text().contains(QStringLiteral("hareketsiz")));

    // Switch observation to evt-popup-001
    const int other_idx = (obs_combo->currentIndex() == 0) ? 1 : 0;
    obs_combo->setCurrentIndex(other_idx);
    EXPECT_EQ(dialog.activeEventUuid(), QStringLiteral("evt-popup-001"));
    EXPECT_TRUE(model_lbl->text().contains(QStringLiteral("yolo11n_sar")));
    EXPECT_TRUE(latency_lbl->text().contains(QStringLiteral("180")));
    EXPECT_NE(dialog.fullImagePixmap().toImage(), full_pix.toImage());

    // Copy coordinates
    copy_btn->click();
    const QString clip = QApplication::clipboard()->text();
    EXPECT_TRUE(clip.contains(QString::number(target_opt->lat_deg, 'f', 4)));
    EXPECT_TRUE(clip.contains(QString::number(target_opt->lon_deg, 'f', 4)));

    // Operator verification signal + badge update
    QSignalSpy op_spy(&dialog, &PinPopupDialog::operatorStatusSubmitted);
    note_edit->setText(QStringLiteral("Ekip yonlendirildi"));
    confirm_btn->click();
    ASSERT_EQ(op_spy.count(), 1);
    EXPECT_EQ(op_spy.at(0).at(0).toUInt(), 1U);
    EXPECT_EQ(op_spy.at(0).at(1).value<OperatorStatus>(), OperatorStatus::Confirmed);
    EXPECT_EQ(op_spy.at(0).at(2).toString(), QStringLiteral("Ekip yonlendirildi"));
    EXPECT_EQ(status_badge->property("badge").toString(), QStringLiteral("success"));

    fp_btn->click();
    ASSERT_EQ(op_spy.count(), 2);
    EXPECT_EQ(op_spy.at(1).at(1).value<OperatorStatus>(), OperatorStatus::FalsePositive);

    // Focus map signal
    QSignalSpy focus_spy(&dialog, &PinPopupDialog::focusMapRequested);
    focus_btn->click();
    ASSERT_EQ(focus_spy.count(), 1);
    EXPECT_DOUBLE_EQ(focus_spy.at(0).at(0).toDouble(), target_opt->lat_deg);
    EXPECT_DOUBLE_EQ(focus_spy.at(0).at(1).toDouble(), target_opt->lon_deg);

    // 3-color triage badge + manual override signal
    auto* triage_badge = dialog.findChild<QLabel*>(QStringLiteral("vlmTriageBadge"));
    auto* triage_combo = dialog.findChild<QComboBox*>(QStringLiteral("triageOverrideCombo"));
    auto* triage_apply = dialog.findChild<QPushButton*>(QStringLiteral("applyTriageButton"));
    ASSERT_NE(triage_badge, nullptr);
    ASSERT_NE(triage_combo, nullptr);
    ASSERT_NE(triage_apply, nullptr);

    QSignalSpy triage_spy(&dialog, &PinPopupDialog::triageOverrideSubmitted);
    const int green_idx = triage_combo->findData(QStringLiteral("yesil"));
    ASSERT_GE(green_idx, 0);
    triage_combo->setCurrentIndex(green_idx);
    triage_apply->click();
    ASSERT_EQ(triage_spy.count(), 1);
    EXPECT_EQ(triage_spy.at(0).at(0).toUInt(), 1U);
    EXPECT_EQ(triage_spy.at(0).at(1).toString(), QStringLiteral("yesil"));
    EXPECT_TRUE(triage_badge->text().contains(QStringLiteral("YEŞİL")));

    const int red_idx = triage_combo->findData(QStringLiteral("kirmizi"));
    ASSERT_GE(red_idx, 0);
    triage_combo->setCurrentIndex(red_idx);
    triage_apply->click();
    ASSERT_EQ(triage_spy.count(), 2);
    EXPECT_TRUE(triage_badge->text().contains(QStringLiteral("KIRMIZI")));

    // VLM request signal
    QSignalSpy vlm_spy(&dialog, &PinPopupDialog::vlmAnalysisRequested);
    EXPECT_TRUE(vlm_req_btn->isEnabled());
    vlm_req_btn->click();
    ASSERT_EQ(vlm_spy.count(), 1);
    EXPECT_EQ(vlm_spy.at(0).at(0).toString(), QStringLiteral("evt-popup-001"));

    // Empty detections + no VLM disables request button & shows fallback labels
    SarTarget empty_target{};
    empty_target.target_id = 99;
    empty_target.vlm_status = VlmStatus::NotRun;
    empty_target.has_vlm_assessment = false;
    dialog.setTarget(empty_target, {});
    EXPECT_TRUE(dialog.activeEventUuid().isEmpty());
    EXPECT_FALSE(vlm_req_btn->isEnabled());
    EXPECT_EQ(vlm_pos->text(), QStringLiteral("-"));
    EXPECT_EQ(vlm_sum->text(), QStringLiteral("Veri bekleniyor"));
    EXPECT_TRUE(dialog.fullImagePixmap().isNull());
    EXPECT_TRUE(dialog.roiImagePixmap().isNull());

    store.close();
}

bool waitForPanelFrames(QTcpSocket& socket,
                        sar::wire::FrameDecoder& decoder,
                        std::vector<sar::wire::RawFrame>& out_frames,
                        std::size_t min_count,
                        int timeout_ms = 2000) {
    return QTest::qWaitFor([&]() {
        if (socket.bytesAvailable() > 0) {
            const QByteArray chunk = socket.readAll();
            const auto res = decoder.feed(std::span<const std::uint8_t>(
                reinterpret_cast<const std::uint8_t*>(chunk.constData()),
                static_cast<std::size_t>(chunk.size())));
            if (!res.ok()) {
                ADD_FAILURE() << "Client decoder error: " << res.error.message;
                return false;
            }
            for (const auto& f : *res.value) {
                out_frames.push_back(f);
            }
        }
        return out_frames.size() >= min_count;
    }, timeout_ms);
}

QByteArray encodePanelSarFrame(sar::wire::MessageType type,
                               const sar::Result<std::string>& json_res) {
    if (!json_res.ok()) {
        ADD_FAILURE() << "JSON serialization failed: " << json_res.error.message;
        return {};
    }
    const auto framed = sar::wire::encodeFrame(type, *json_res.value);
    if (!framed.ok()) {
        ADD_FAILURE() << "Frame encoding failed: " << framed.error.message;
        return {};
    }
    return QByteArray(reinterpret_cast<const char*>(framed.value->data()),
                      static_cast<qsizetype>(framed.value->size()));
}

TEST(SarUiTest, SarPanelFiltersDetectionsUpdatesPiHealthAndEmitsCameraMountVisionCmd) {
    ASSERT_NE(qApp, nullptr);
    sar::gcs::applyCockpitTheme(*qApp);

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    sar::gcs::SarDetectionStore store(
        QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    sar::gcs::SarBridgeServer server(&store);
    ASSERT_TRUE(server.start(QHostAddress::LocalHost, 0));

    QTcpSocket client;
    client.connectToHost(QHostAddress::LocalHost, server.serverPort());
    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return client.state() == QAbstractSocket::ConnectedState && server.hasClient();
    }, 2000));

    sar::gcs::SarPanel panel(&store, &server);
    panel.resize(310, 680);
    panel.show();
    auto* tabs = panel.findChild<QTabWidget*>(QStringLiteral("sarTabs"));
    auto* filter_combo = panel.findChild<QComboBox*>(QStringLiteral("sarFilterCombo"));
    auto* hide_fp_check = panel.findChild<QCheckBox*>(QStringLiteral("hideFalsePositivesCheck"));
    auto* targets_table = panel.findChild<QTableWidget*>(QStringLiteral("sarTargetsTable"));
    auto* open_popup_btn = panel.findChild<QPushButton*>(QStringLiteral("sarOpenPopupButton"));
    auto* focus_btn = panel.findChild<QPushButton*>(QStringLiteral("sarFocusTargetButton"));
    auto* server_badge = panel.findChild<QLabel*>(QStringLiteral("sarServerStatusBadge"));
    auto* peer_lbl = panel.findChild<QLabel*>(QStringLiteral("sarPeerLabel"));
    auto* server_port_spin = panel.findChild<QSpinBox*>(QStringLiteral("sarServerPortSpin"));
    auto* server_toggle_btn = panel.findChild<QPushButton*>(QStringLiteral("sarServerToggleButton"));

    ASSERT_NE(tabs, nullptr);
    ASSERT_NE(filter_combo, nullptr);
    ASSERT_NE(hide_fp_check, nullptr);
    ASSERT_NE(targets_table, nullptr);
    ASSERT_NE(open_popup_btn, nullptr);
    ASSERT_NE(focus_btn, nullptr);

    EXPECT_LE(panel.minimumSizeHint().width(), 310)
        << "tabBar=" << tabs->tabBar()->minimumSizeHint().width()
        << " p0=" << tabs->widget(0)->minimumSizeHint().width();
    auto* scroll1 = qobject_cast<QScrollArea*>(tabs->widget(1));
    auto* scroll2 = qobject_cast<QScrollArea*>(tabs->widget(2));
    ASSERT_NE(scroll1, nullptr);
    ASSERT_NE(scroll2, nullptr);
    ASSERT_NE(scroll1->widget(), nullptr);
    ASSERT_NE(scroll2->widget(), nullptr);
    EXPECT_LE(scroll1->widget()->minimumSizeHint().width(), 300);
    EXPECT_LE(scroll2->widget()->minimumSizeHint().width(), 300);
    ASSERT_NE(server_badge, nullptr);
    ASSERT_NE(peer_lbl, nullptr);
    ASSERT_NE(server_port_spin, nullptr);
    ASSERT_NE(server_toggle_btn, nullptr);
    EXPECT_EQ(tabs->count(), 3);
    EXPECT_EQ(server_badge->property("badge").toString(), QStringLiteral("success"));
    EXPECT_EQ(server_port_spin->value(), static_cast<int>(server.serverPort()));

    // Ingest a Pending target and a Confirmed target (>20m apart)
    const GeoPoint p1{40.905125, 29.277744};
    const auto p2_res = sar::geo::offsetMetersToGeo(p1, 25.0, 0.0);
    ASSERT_TRUE(p2_res.ok());

    const auto ing1 = store.ingestDetection(
        makeEventAt("panel-evt-1", p1, 0.82, NormalizedBbox{0.3, 0.3, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'140LL);
    const auto ing2 = store.ingestDetection(
        makeEventAt("panel-evt-2", *p2_res.value, 0.94, NormalizedBbox{0.5, 0.4, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'190LL);
    ASSERT_TRUE(store.updateOperatorStatus(ing2.target_id, OperatorStatus::Confirmed));

    EXPECT_EQ(targets_table->rowCount(), 2);
    EXPECT_EQ(targets_table->columnCount(), 7);

    // Filter to Bekleyen (Pending) -> 1 row
    const int pending_idx = filter_combo->findData(static_cast<int>(OperatorStatus::Pending));
    ASSERT_GE(pending_idx, 0);
    filter_combo->setCurrentIndex(pending_idx);
    ASSERT_EQ(targets_table->rowCount(), 1);
    EXPECT_EQ(targets_table->item(0, 0)->data(Qt::UserRole).toUInt(), ing1.target_id);

    // Filter to Onayli (Confirmed) -> 1 row
    const int confirmed_idx = filter_combo->findData(static_cast<int>(OperatorStatus::Confirmed));
    ASSERT_GE(confirmed_idx, 0);
    filter_combo->setCurrentIndex(confirmed_idx);
    ASSERT_EQ(targets_table->rowCount(), 1);
    EXPECT_EQ(targets_table->item(0, 0)->data(Qt::UserRole).toUInt(), ing2.target_id);

    // Back to Tumu (-1)
    const int all_idx = filter_combo->findData(-1);
    ASSERT_GE(all_idx, 0);
    filter_combo->setCurrentIndex(all_idx);
    ASSERT_EQ(targets_table->rowCount(), 2);

    // Hide false positives toggle emits signal
    QSignalSpy hide_fp_spy(&panel, &sar::gcs::SarPanel::hideFalsePositivesToggled);
    hide_fp_check->setChecked(true);
    ASSERT_EQ(hide_fp_spy.count(), 1);
    EXPECT_TRUE(hide_fp_spy.at(0).at(0).toBool());

    // Selection + button + double-click open popup / focus signals
    QSignalSpy popup_spy(&panel, &sar::gcs::SarPanel::openTargetPopupRequested);
    QSignalSpy focus_spy(&panel, &sar::gcs::SarPanel::focusTargetRequested);
    QSignalSpy selected_spy(&panel, &sar::gcs::SarPanel::targetSelected);
    targets_table->selectRow(0);
    EXPECT_EQ(selected_spy.count(), 1);
    EXPECT_EQ(selected_spy.at(0).at(0).toUInt(), ing1.target_id);
    open_popup_btn->click();
    focus_btn->click();
    emit targets_table->cellDoubleClicked(1, 0);

    // Programmatic selectTarget() updates row without re-emitting targetSelected()
    panel.selectTarget(ing2.target_id);
    EXPECT_EQ(selected_spy.count(), 1);
    EXPECT_EQ(targets_table->currentRow(), 1);

    ASSERT_EQ(popup_spy.count(), 2);
    EXPECT_EQ(popup_spy.at(0).at(0).toUInt(), ing1.target_id);
    EXPECT_EQ(popup_spy.at(1).at(0).toUInt(), ing2.target_id);
    ASSERT_EQ(focus_spy.count(), 1);
    EXPECT_EQ(focus_spy.at(0).at(0).toUInt(), ing1.target_id);

    // Switch to Tab 1 (Pi 5 Saglik & Kontrol) and send PI_HEALTH over TCP
    tabs->setCurrentIndex(1);
    sar::msg::PiHealth health{};
    health.ts_ms = 1'700'000'110'000LL;
    health.fps = 27.4;
    health.cpu_temp_c = 61.5;
    health.cpu_load_pct = 52.0;
    health.mem_pct = 44.8;
    health.unsynced_count = 3;
    health.wifi_rssi_dbm = -58;
    health.camera_ok = true;
    health.mavlink_ok = true;
    health.active_model = "yolo11s_sar";
    health.dedup_radius_m = 5.0;
    health.camera_mount = CameraMount{-75.0, 0.0, 0.0, MountFrame::BodyFixed};

    const QByteArray health_bytes = encodePanelSarFrame(
        sar::wire::MessageType::PiHealth, sar::msg::serializePiHealth(health));
    ASSERT_EQ(client.write(health_bytes), health_bytes.size());
    client.flush();

    auto* fps_lbl = panel.findChild<QLabel*>(QStringLiteral("healthFpsValue"));
    auto* temp_lbl = panel.findChild<QLabel*>(QStringLiteral("healthCpuTempValue"));
    auto* load_lbl = panel.findChild<QLabel*>(QStringLiteral("healthCpuLoadValue"));
    auto* mem_lbl = panel.findChild<QLabel*>(QStringLiteral("healthMemValue"));
    auto* unsynced_lbl = panel.findChild<QLabel*>(QStringLiteral("healthUnsyncedValue"));
    auto* rssi_lbl = panel.findChild<QLabel*>(QStringLiteral("healthRssiValue"));
    auto* cam_badge = panel.findChild<QLabel*>(QStringLiteral("healthCameraBadge"));
    auto* mav_badge = panel.findChild<QLabel*>(QStringLiteral("healthMavlinkBadge"));
    auto* model_lbl = panel.findChild<QLabel*>(QStringLiteral("healthModelValue"));

    ASSERT_NE(fps_lbl, nullptr);
    ASSERT_NE(temp_lbl, nullptr);
    ASSERT_NE(load_lbl, nullptr);
    ASSERT_NE(mem_lbl, nullptr);
    ASSERT_NE(unsynced_lbl, nullptr);
    ASSERT_NE(rssi_lbl, nullptr);
    ASSERT_NE(cam_badge, nullptr);
    ASSERT_NE(mav_badge, nullptr);
    ASSERT_NE(model_lbl, nullptr);

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return fps_lbl->text().contains(QStringLiteral("27.4"));
    }, 2000));
    EXPECT_TRUE(temp_lbl->text().contains(QStringLiteral("61.5")));
    EXPECT_TRUE(load_lbl->text().contains(QStringLiteral("52")));
    EXPECT_TRUE(mem_lbl->text().contains(QStringLiteral("44.8")));
    EXPECT_TRUE(unsynced_lbl->text().contains(QStringLiteral("3")));
    EXPECT_TRUE(rssi_lbl->text().contains(QStringLiteral("-58")));
    EXPECT_EQ(cam_badge->property("badge").toString(), QStringLiteral("success"));
    EXPECT_EQ(mav_badge->property("badge").toString(), QStringLiteral("success"));
    EXPECT_TRUE(model_lbl->text().contains(QStringLiteral("yolo11s_sar")));

    // 2-axis camera mount command (SET_CAMERA_MOUNT)
    auto* pitch_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("mountPitchSpin"));
    auto* roll_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("mountRollSpin"));
    auto* yaw_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("mountYawSpin"));
    auto* frame_combo = panel.findChild<QComboBox*>(QStringLiteral("mountFrameCombo"));
    auto* apply_mount_btn = panel.findChild<QPushButton*>(QStringLiteral("applyMountButton"));
    auto* cmd_feedback_lbl = panel.findChild<QLabel*>(QStringLiteral("visionCmdFeedbackLabel"));

    ASSERT_NE(pitch_spin, nullptr);
    ASSERT_NE(roll_spin, nullptr);
    ASSERT_NE(yaw_spin, nullptr);
    ASSERT_NE(frame_combo, nullptr);
    ASSERT_NE(apply_mount_btn, nullptr);
    ASSERT_NE(cmd_feedback_lbl, nullptr);

    pitch_spin->setValue(-60.0);
    roll_spin->setValue(5.0);
    yaw_spin->setValue(10.0);
    const int earth_idx = frame_combo->findData(QStringLiteral("earth_stabilized"));
    ASSERT_GE(earth_idx, 0);
    frame_combo->setCurrentIndex(earth_idx);
    apply_mount_btn->click();

    sar::wire::FrameDecoder client_dec;
    std::vector<sar::wire::RawFrame> rx_frames;
    ASSERT_TRUE(waitForPanelFrames(client, client_dec, rx_frames, 1));
    ASSERT_EQ(rx_frames[0].msg_type, sar::wire::MessageType::VisionCmd);

    const auto mount_cmd = sar::msg::deserializeVisionCmd(rx_frames[0].header_json);
    ASSERT_TRUE(mount_cmd.ok()) << mount_cmd.error.message;
    EXPECT_EQ(mount_cmd.value->action, sar::msg::VisionCmdAction::SetCameraMount);

    const QJsonObject mount_params =
        QJsonDocument::fromJson(QByteArray::fromStdString(mount_cmd.value->params_json)).object();
    EXPECT_DOUBLE_EQ(mount_params.value(QStringLiteral("pitch_deg")).toDouble(), -60.0);
    EXPECT_DOUBLE_EQ(mount_params.value(QStringLiteral("roll_deg")).toDouble(), 5.0);
    EXPECT_DOUBLE_EQ(mount_params.value(QStringLiteral("yaw_deg")).toDouble(), 10.0);
    EXPECT_EQ(mount_params.value(QStringLiteral("frame")).toString(),
              QStringLiteral("earth_stabilized"));

    // Reply with VISION_CMD_ACK and verify feedback label updates
    const sar::msg::VisionCmdAck ack{
        .cmd_id = mount_cmd.value->cmd_id,
        .accepted = true,
        .message = "Mount angle applied",
    };
    const QByteArray ack_bytes = encodePanelSarFrame(
        sar::wire::MessageType::VisionCmdAck, sar::msg::serializeVisionCmdAck(ack));
    ASSERT_EQ(client.write(ack_bytes), ack_bytes.size());
    client.flush();

    ASSERT_TRUE(QTest::qWaitFor([&]() {
        return cmd_feedback_lbl->text().contains(QStringLiteral("Mount angle applied"));
    }, 2000));

    // Dedup radius updates store locally AND emits SET_DEDUP_RADIUS
    auto* dedup_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("dedupRadiusSpin"));
    auto* apply_dedup_btn = panel.findChild<QPushButton*>(QStringLiteral("applyDedupButton"));
    ASSERT_NE(dedup_spin, nullptr);
    ASSERT_NE(apply_dedup_btn, nullptr);
    dedup_spin->setValue(8.5);
    apply_dedup_btn->click();
    EXPECT_DOUBLE_EQ(store.deduplicationRadiusMeters(), 8.5);
    ASSERT_TRUE(waitForPanelFrames(client, client_dec, rx_frames, 2));
    const auto dedup_cmd = sar::msg::deserializeVisionCmd(rx_frames[1].header_json);
    ASSERT_TRUE(dedup_cmd.ok());
    EXPECT_EQ(dedup_cmd.value->action, sar::msg::VisionCmdAction::SetDedupRadius);
    const QJsonObject dedup_params =
        QJsonDocument::fromJson(QByteArray::fromStdString(dedup_cmd.value->params_json)).object();
    EXPECT_DOUBLE_EQ(dedup_params.value(QStringLiteral("dedup_radius_m")).toDouble(), 8.5);

    // Quick commands + model + geo_mode + server toggle
    auto* pause_btn = panel.findChild<QPushButton*>(QStringLiteral("pauseVisionButton"));
    auto* resume_btn = panel.findChild<QPushButton*>(QStringLiteral("resumeVisionButton"));
    auto* capture_btn = panel.findChild<QPushButton*>(QStringLiteral("captureNowButton"));
    auto* model_combo = panel.findChild<QComboBox*>(QStringLiteral("modelCombo"));
    auto* apply_model_btn = panel.findChild<QPushButton*>(QStringLiteral("applyModelButton"));
    auto* geo_combo = panel.findChild<QComboBox*>(QStringLiteral("geoModeCombo"));
    auto* apply_geo_btn = panel.findChild<QPushButton*>(QStringLiteral("applyGeoModeButton"));
    ASSERT_NE(pause_btn, nullptr);
    ASSERT_NE(resume_btn, nullptr);
    ASSERT_NE(capture_btn, nullptr);
    ASSERT_NE(model_combo, nullptr);
    ASSERT_NE(apply_model_btn, nullptr);
    ASSERT_NE(geo_combo, nullptr);
    ASSERT_NE(apply_geo_btn, nullptr);

    pause_btn->click();
    resume_btn->click();
    capture_btn->click();
    model_combo->setCurrentText(QStringLiteral("yolo11m"));
    apply_model_btn->click();
    const int level_idx = geo_combo->findData(QStringLiteral("level_vehicle"));
    ASSERT_GE(level_idx, 0);
    geo_combo->setCurrentIndex(level_idx);
    apply_geo_btn->click();

    ASSERT_TRUE(waitForPanelFrames(client, client_dec, rx_frames, 7));
    EXPECT_EQ(sar::msg::deserializeVisionCmd(rx_frames[2].header_json).value->action,
              sar::msg::VisionCmdAction::Pause);
    EXPECT_EQ(sar::msg::deserializeVisionCmd(rx_frames[3].header_json).value->action,
              sar::msg::VisionCmdAction::Resume);
    EXPECT_EQ(sar::msg::deserializeVisionCmd(rx_frames[4].header_json).value->action,
              sar::msg::VisionCmdAction::CaptureNow);
    const auto model_cmd = sar::msg::deserializeVisionCmd(rx_frames[5].header_json);
    ASSERT_TRUE(model_cmd.ok());
    EXPECT_EQ(model_cmd.value->action, sar::msg::VisionCmdAction::SetModel);
    EXPECT_EQ(QJsonDocument::fromJson(QByteArray::fromStdString(model_cmd.value->params_json))
                  .object()
                  .value(QStringLiteral("model_name"))
                  .toString(),
              QStringLiteral("yolo11m"));
    const auto geo_cmd = sar::msg::deserializeVisionCmd(rx_frames[6].header_json);
    ASSERT_TRUE(geo_cmd.ok());
    EXPECT_EQ(geo_cmd.value->action, sar::msg::VisionCmdAction::SetGeoMode);
    EXPECT_EQ(QJsonDocument::fromJson(QByteArray::fromStdString(geo_cmd.value->params_json))
                  .object()
                  .value(QStringLiteral("geo_mode"))
                  .toString(),
              QStringLiteral("level_vehicle"));

    QSignalSpy server_state_spy(&panel, &sar::gcs::SarPanel::serverStateChanged);
    server_toggle_btn->click();
    EXPECT_FALSE(server.isListening());
    EXPECT_EQ(server_badge->property("badge").toString(), QStringLiteral("muted"));
    ASSERT_EQ(server_state_spy.count(), 1);
    EXPECT_FALSE(server_state_spy.at(0).at(0).toBool());

    server.stop();
    store.close();
}

TEST(SarUiTest, SarPanelManagesGroundTruthCalculatesKpiAndExportsCsv) {
    ASSERT_NE(qApp, nullptr);
    sar::gcs::applyCockpitTheme(*qApp);

    QTemporaryDir temp_dir;
    ASSERT_TRUE(temp_dir.isValid());

    sar::gcs::SarDetectionStore store(
        QStringLiteral(":memory:"), temp_dir.filePath(QStringLiteral("captures")));
    ASSERT_TRUE(store.open());

    const GeoPoint det_pt{40.905125, 29.277744};
    (void)store.ingestDetection(
        makeEventAt("gt-kpi-evt-1", det_pt, 0.90, NormalizedBbox{0.4, 0.4, 0.1, 0.2}),
        QByteArray(), 1'700'000'000'150LL);

    sar::msg::PiHealth h{};
    h.ts_ms = 1'700'000'001'000LL;
    h.fps = 24.0;
    h.cpu_temp_c = 55.0;
    h.cpu_load_pct = 40.0;
    h.mem_pct = 50.0;
    h.camera_ok = true;
    h.mavlink_ok = true;
    h.active_model = "yolo11n";
    h.dedup_radius_m = 5.0;
    store.logPiHealth(h, 1'700'000'001'050LL);

    sar::gcs::SarPanel panel(&store);
    panel.resize(310, 680);
    panel.show();

    auto* tabs = panel.findChild<QTabWidget*>(QStringLiteral("sarTabs"));
    auto* gt_label_edit = panel.findChild<QLineEdit*>(QStringLiteral("gtLabelEdit"));
    auto* gt_lat_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("gtLatSpin"));
    auto* gt_lon_spin = panel.findChild<QDoubleSpinBox*>(QStringLiteral("gtLonSpin"));
    auto* gt_pick_btn = panel.findChild<QPushButton*>(QStringLiteral("gtPickMapButton"));
    auto* gt_add_btn = panel.findChild<QPushButton*>(QStringLiteral("gtAddButton"));
    auto* gt_remove_btn = panel.findChild<QPushButton*>(QStringLiteral("gtRemoveButton"));
    auto* show_gt_err_check = panel.findChild<QCheckBox*>(QStringLiteral("showGtErrorsCheck"));
    auto* gt_table = panel.findChild<QTableWidget*>(QStringLiteral("gtTable"));
    auto* kpi_det_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiDetectionsValue"));
    auto* kpi_targets_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiTargetsValue"));
    auto* kpi_dup_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiDupRatioValue"));
    auto* kpi_lat_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiLatencyValue"));
    auto* kpi_fps_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiFpsValue"));
    auto* kpi_pos_lbl = panel.findChild<QLabel*>(QStringLiteral("kpiPosErrorValue"));
    auto* export_btn = panel.findChild<QPushButton*>(QStringLiteral("exportSarCsvButton"));

    ASSERT_NE(tabs, nullptr);
    ASSERT_NE(gt_label_edit, nullptr);
    ASSERT_NE(gt_lat_spin, nullptr);
    ASSERT_NE(gt_lon_spin, nullptr);
    ASSERT_NE(gt_pick_btn, nullptr);
    ASSERT_NE(gt_add_btn, nullptr);
    ASSERT_NE(gt_remove_btn, nullptr);
    ASSERT_NE(show_gt_err_check, nullptr);
    ASSERT_NE(gt_table, nullptr);
    ASSERT_NE(kpi_det_lbl, nullptr);
    ASSERT_NE(kpi_targets_lbl, nullptr);
    ASSERT_NE(kpi_dup_lbl, nullptr);
    ASSERT_NE(kpi_lat_lbl, nullptr);
    ASSERT_NE(kpi_fps_lbl, nullptr);
    ASSERT_NE(kpi_pos_lbl, nullptr);
    ASSERT_NE(export_btn, nullptr);

    tabs->setCurrentIndex(2);

    // Map pick toggle -> setPickedGroundTruthLocation populates spins & unchecks toggle
    QSignalSpy pick_spy(&panel, &sar::gcs::SarPanel::gtPickModeRequested);
    gt_pick_btn->click();
    ASSERT_EQ(pick_spy.count(), 1);
    EXPECT_TRUE(pick_spy.at(0).at(0).toBool());

    panel.setPickedGroundTruthLocation(40.905200, 29.277800);
    EXPECT_DOUBLE_EQ(gt_lat_spin->value(), 40.905200);
    EXPECT_DOUBLE_EQ(gt_lon_spin->value(), 29.277800);
    EXPECT_FALSE(gt_pick_btn->isChecked());

    // Add GT -> populates gtTable & updates KPI card
    gt_label_edit->setText(QStringLiteral("GT-Alpha"));
    gt_add_btn->click();

    ASSERT_EQ(gt_table->rowCount(), 1);
    ASSERT_EQ(store.groundTruthPoints().size(), 1);
    EXPECT_EQ(gt_table->item(0, 1)->text(), QStringLiteral("GT-Alpha"));
    EXPECT_EQ(kpi_det_lbl->text(), QStringLiteral("1"));
    EXPECT_TRUE(kpi_fps_lbl->text().contains(QStringLiteral("24.0")));
    EXPECT_TRUE(kpi_pos_lbl->text().contains(QStringLiteral("(N=1)")));
    EXPECT_TRUE(kpi_pos_lbl->text().contains(QStringLiteral("±")));

    // Toggle show GT errors checkbox
    QSignalSpy gt_err_spy(&panel, &sar::gcs::SarPanel::showGroundTruthErrorsToggled);
    show_gt_err_check->setChecked(false);
    ASSERT_EQ(gt_err_spy.count(), 1);
    EXPECT_FALSE(gt_err_spy.at(0).at(0).toBool());

    // Export CSV bundle to directory
    const QString csv_dir = temp_dir.filePath(QStringLiteral("csv_bundle"));
    QString export_err;
    ASSERT_TRUE(panel.exportCsvToDirectory(csv_dir, &export_err)) << export_err.toStdString();
    EXPECT_TRUE(QFileInfo::exists(csv_dir + QStringLiteral("/sar_detections.csv")));
    EXPECT_TRUE(QFileInfo::exists(csv_dir + QStringLiteral("/sar_gt_errors.csv")));
    EXPECT_TRUE(QFileInfo::exists(csv_dir + QStringLiteral("/sar_pi_health.csv")));
    EXPECT_TRUE(QFileInfo::exists(csv_dir + QStringLiteral("/sar_kpi_summary.csv")));

    // Remove selected GT -> clears gtTable & store
    gt_table->selectRow(0);
    gt_remove_btn->click();
    EXPECT_EQ(gt_table->rowCount(), 0);
    EXPECT_TRUE(store.groundTruthPoints().isEmpty());
    EXPECT_TRUE(kpi_pos_lbl->text().contains(QStringLiteral("(N=0)")));

    store.close();
}

} // namespace
