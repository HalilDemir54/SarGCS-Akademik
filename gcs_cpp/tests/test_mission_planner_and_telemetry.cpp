#include <gtest/gtest.h>

#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QTableWidget>

#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/mission_planner.hpp"
#include "core/mavlink/parameter_manager.hpp"
#include "ui/parameter_panel.hpp"
#include "ui/telemetry_plot_widget.hpp"

using namespace sar::gcs;

TEST(MissionPlannerTest, GeneratesSarSurveyGridWithLanesAndRtl) {
    SurveyGridParams p;
    p.center_lat = 40.905125;
    p.center_lon = 29.277744;
    p.width_m = 100.0;
    p.height_m = 60.0;
    p.spacing_m = 20.0;
    p.altitude_m = 30.0;
    p.heading_deg = 0.0;
    p.include_rtl = true;

    const QList<MissionItem> items = generateSarSurveyGrid(p);
    // 60 / 20 + 1 = 4 lanes -> 8 waypoints + 1 RTL = 9
    ASSERT_EQ(items.size(), 9);
    EXPECT_EQ(items.first().command, 16);
    EXPECT_FLOAT_EQ(items.first().alt_m, 30.0f);
    EXPECT_EQ(items.last().command, 20);

    GeofenceConfig fence;
    fence.enabled = true;
    fence.max_alt_m = 60.0;
    const MissionValidationReport rep = validateMission(items, fence, 5.0);
    EXPECT_TRUE(rep.ok);
    EXPECT_TRUE(rep.warnings.isEmpty());
    EXPECT_GT(rep.total_distance_m, 350.0);
    EXPECT_GT(rep.est_duration_s, 70.0);
}

TEST(MissionPlannerTest, GeneratesOrbitPatternAndRoundTripsQgcWpl) {
    OrbitMissionParams p;
    p.radius_m = 25.0;
    p.altitude_m = 20.0;
    p.points = 12;
    p.include_rtl = true;

    const QList<MissionItem> items = generateOrbitMission(p);
    ASSERT_EQ(items.size(), 13);
    EXPECT_EQ(items.last().command, 20);

    const QString wpl = exportQgcWaypoints(items);
    EXPECT_TRUE(wpl.startsWith(QStringLiteral("QGC WPL 110")));

    const QList<MissionItem> parsed = parseQgcWaypoints(wpl);
    ASSERT_EQ(parsed.size(), items.size());
    EXPECT_NEAR(parsed.at(0).lat, items.at(0).lat, 1e-6);
    EXPECT_NEAR(parsed.at(0).lon, items.at(0).lon, 1e-6);
    EXPECT_EQ(parsed.last().command, 20);
}

TEST(MissionPlannerTest, ValidatesGeofenceAltitudeAndMissingRtl) {
    QList<MissionItem> items;
    MissionItem wp;
    wp.seq = 0;
    wp.command = 16;
    wp.lat = 40.905125;
    wp.lon = 29.277744;
    wp.alt_m = 120.0f;
    items.append(wp);

    GeofenceConfig fence;
    fence.enabled = true;
    fence.max_alt_m = 80.0;

    const MissionValidationReport rep = validateMission(items, fence);
    EXPECT_FALSE(rep.ok);
    ASSERT_FALSE(rep.errors.isEmpty());
    EXPECT_TRUE(rep.errors.first().contains(QStringLiteral("FENCE_ALT_MAX")));
    ASSERT_FALSE(rep.warnings.isEmpty());
    EXPECT_TRUE(rep.warnings.first().contains(QStringLiteral("RTL")));
}

TEST(ParameterPanelTest, FiltersByCategoryTracksModifiedAndReverts) {
    MavlinkSession session;
    ParameterManager pm(&session);
    ParameterPanel panel(&pm);

    QList<ParamEntry> params;
    params.append(ParamEntry{QStringLiteral("FS_THR_ENABLE"), 1.0f, 9, 0});
    params.append(ParamEntry{QStringLiteral("FS_BATT_ENABLE"), 0.0f, 9, 1});
    params.append(ParamEntry{QStringLiteral("FENCE_ENABLE"), 1.0f, 9, 2});
    params.append(ParamEntry{QStringLiteral("SERIAL2_PROTOCOL"), 2.0f, 9, 3});
    emit pm.parametersSynced(params);

    auto* table = panel.findChild<QTableWidget*>(QStringLiteral("paramTable"));
    auto* cat = panel.findChild<QComboBox*>(QStringLiteral("paramCategoryCombo"));
    auto* mod_chk = panel.findChild<QCheckBox*>(QStringLiteral("paramModifiedOnlyCheck"));
    auto* revert_btn = panel.findChild<QPushButton*>(QStringLiteral("paramRevertButton"));
    auto* audit_btn = panel.findChild<QPushButton*>(QStringLiteral("paramSafetyAuditButton"));
    auto* status = panel.findChild<QLabel*>(QStringLiteral("paramStatusLabel"));
    ASSERT_NE(table, nullptr);
    ASSERT_NE(cat, nullptr);
    ASSERT_NE(mod_chk, nullptr);
    ASSERT_NE(revert_btn, nullptr);
    ASSERT_NE(audit_btn, nullptr);
    ASSERT_NE(status, nullptr);
    ASSERT_EQ(table->rowCount(), 4);

    // Category filter: Failsafe -> only FS_* rows visible
    cat->setCurrentIndex(cat->findData(QStringLiteral("FAILSAFE")));
    int visible = 0;
    for (int r = 0; r < table->rowCount(); ++r) {
        if (!table->isRowHidden(r)) {
            ++visible;
        }
    }
    EXPECT_EQ(visible, 2);

    // Reset category & edit FENCE_ENABLE
    cat->setCurrentIndex(cat->findData(QStringLiteral("ALL")));
    for (int r = 0; r < table->rowCount(); ++r) {
        if (table->item(r, 0)->text() == QStringLiteral("FENCE_ENABLE")) {
            table->item(r, 1)->setText(QStringLiteral("0"));
        }
    }

    mod_chk->setChecked(true);
    visible = 0;
    for (int r = 0; r < table->rowCount(); ++r) {
        if (!table->isRowHidden(r)) {
            ++visible;
        }
    }
    EXPECT_EQ(visible, 1);

    // Safety audit catches FS_BATT_ENABLE and modified FENCE_ENABLE
    audit_btn->click();
    EXPECT_TRUE(status->text().contains(QStringLiteral("FS_BATT_ENABLE")));
    EXPECT_TRUE(status->text().contains(QStringLiteral("FENCE_ENABLE")));

    // Revert restores FENCE_ENABLE back to 1
    revert_btn->click();
    EXPECT_TRUE(status->text().contains(QStringLiteral("1")));
}

TEST(TelemetryPlotWidgetTest, IngestsSamplesAndRendersCleanly) {
    TelemetryPlotWidget plot;
    plot.resize(280, 140);

    VehicleState s;
    for (int i = 0; i < 10; ++i) {
        s.rel_alt_m = 10.0 + i * 2.0;
        s.groundspeed_mps = 4.0 + i * 0.2;
        s.battery_v = 12.6 - i * 0.05;
        s.packet_loss_pct = 0.5 * i;
        plot.addSample(s);
    }
    EXPECT_EQ(plot.sampleCount(), 10);

    plot.setMetric(TelemetryPlotWidget::Metric::BatteryV);
    EXPECT_EQ(plot.currentMetric(), TelemetryPlotWidget::Metric::BatteryV);
    const QPixmap snap = plot.grab();
    EXPECT_FALSE(snap.isNull());

    plot.clear();
    EXPECT_EQ(plot.sampleCount(), 0);
}
