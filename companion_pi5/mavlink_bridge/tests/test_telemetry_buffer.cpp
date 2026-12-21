#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "sar_bridge/telemetry_buffer.hpp"

namespace {

[[nodiscard]] double angularDistanceDeg(double a_deg, double b_deg) {
    double diff = std::fmod(a_deg - b_deg + 540.0, 360.0) - 180.0;
    return std::abs(diff);
}

TEST(TelemetryBufferTest, RejectsQueryUntilBothPositionAndAttitudeArrive) {
    sar::bridge::TelemetryBuffer buffer;
    EXPECT_EQ(buffer.size(), 0U);
    EXPECT_EQ(buffer.maxStalenessMs(), sar::bridge::TelemetryBuffer::kDefaultMaxStalenessMs);

    {
        const auto res = buffer.queryPoseAt(1000);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    // Even when optional GPS heading is provided, GLOBAL_POSITION_INT alone
    // must NOT mark attitude as ready.
    buffer.recordGlobalPosition(1000, 100, 40.9050, 29.2770, 30.0, 123.0);
    EXPECT_EQ(buffer.size(), 0U);

    {
        const auto res = buffer.queryPoseAt(1000);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    buffer.recordAttitude(1010, 110, -2.5, 1.5, 45.0);
    EXPECT_EQ(buffer.size(), 1U);

    const auto res = buffer.queryPoseAt(1010);
    ASSERT_TRUE(res.ok()) << res.error.message;
    EXPECT_FALSE(res.value->interpolated);
    EXPECT_EQ(res.value->query_ts_mono_ms, 1010);
    EXPECT_EQ(res.value->nearest_sample_age_ms, 0);
    EXPECT_EQ(res.value->bracket_span_ms, 0);
    EXPECT_DOUBLE_EQ(res.value->pose.lat_deg, 40.9050);
    EXPECT_DOUBLE_EQ(res.value->pose.lon_deg, 29.2770);
    EXPECT_DOUBLE_EQ(res.value->pose.rel_alt_m, 30.0);
    EXPECT_DOUBLE_EQ(res.value->pose.roll_deg, -2.5);
    EXPECT_DOUBLE_EQ(res.value->pose.pitch_deg, 1.5);
    EXPECT_DOUBLE_EQ(res.value->pose.yaw_deg, 45.0);

    buffer.clear();
    EXPECT_EQ(buffer.size(), 0U);
    EXPECT_FALSE(buffer.queryPoseAt(1010).ok());

    // Attitude alone before position must also keep buffer empty.
    buffer.recordAttitude(1020, 120, 0.0, 0.0, 90.0);
    EXPECT_EQ(buffer.size(), 0U);
    EXPECT_FALSE(buffer.queryPoseAt(1020).ok());
}

TEST(TelemetryBufferTest, InterpolatesLinearlyAndWrapsYawShortestArc) {
    // Forward wrap: 355° -> 5° across 0°
    {
        sar::bridge::TelemetryBuffer buffer;
        buffer.recordGlobalPosition(1000, 1000, 40.9050, 29.2770, 30.0);
        buffer.recordAttitude(1000, 1000, -4.0, 2.0, 355.0);

        buffer.recordGlobalPosition(1100, 1100, 40.9060, 29.2780, 34.0);
        buffer.recordAttitude(1100, 1100, 4.0, 6.0, 5.0);

        EXPECT_EQ(buffer.size(), 2U);

        const auto mid = buffer.queryPoseAt(1050);
        ASSERT_TRUE(mid.ok()) << mid.error.message;
        EXPECT_TRUE(mid.value->interpolated);
        EXPECT_EQ(mid.value->query_ts_mono_ms, 1050);
        EXPECT_EQ(mid.value->nearest_sample_age_ms, 50);
        EXPECT_EQ(mid.value->bracket_span_ms, 100);
        EXPECT_NEAR(mid.value->pose.lat_deg, 40.9055, 1e-9);
        EXPECT_NEAR(mid.value->pose.lon_deg, 29.2775, 1e-9);
        EXPECT_NEAR(mid.value->pose.rel_alt_m, 32.0, 1e-9);
        EXPECT_NEAR(mid.value->pose.roll_deg, 0.0, 1e-9);
        EXPECT_NEAR(mid.value->pose.pitch_deg, 4.0, 1e-9);
        EXPECT_GE(mid.value->pose.yaw_deg, 0.0);
        EXPECT_LT(mid.value->pose.yaw_deg, 360.0);
        EXPECT_LT(angularDistanceDeg(mid.value->pose.yaw_deg, 0.0), 1e-6);

        // Quarter-step check (t=1025 -> 357.5°, t=1075 -> 2.5°)
        const auto q1 = buffer.queryPoseAt(1025);
        ASSERT_TRUE(q1.ok()) << q1.error.message;
        EXPECT_NEAR(q1.value->pose.yaw_deg, 357.5, 1e-6);

        const auto q3 = buffer.queryPoseAt(1075);
        ASSERT_TRUE(q3.ok()) << q3.error.message;
        EXPECT_NEAR(q3.value->pose.yaw_deg, 2.5, 1e-6);

        // Exact sample hit must not mark interpolated=true
        const auto exact = buffer.queryPoseAt(1000);
        ASSERT_TRUE(exact.ok()) << exact.error.message;
        EXPECT_FALSE(exact.value->interpolated);
        EXPECT_EQ(exact.value->nearest_sample_age_ms, 0);
        EXPECT_EQ(exact.value->bracket_span_ms, 0);
        EXPECT_NEAR(exact.value->pose.yaw_deg, 355.0, 1e-9);
    }

    // Reverse wrap: 5° -> 355° across 0°
    {
        sar::bridge::TelemetryBuffer buffer;
        buffer.recordGlobalPosition(2000, 2000, 40.9050, 29.2770, 30.0);
        buffer.recordAttitude(2000, 2000, 0.0, 0.0, 5.0);

        buffer.recordGlobalPosition(2100, 2100, 40.9060, 29.2780, 32.0);
        buffer.recordAttitude(2100, 2100, 0.0, 0.0, 355.0);

        const auto mid = buffer.queryPoseAt(2050);
        ASSERT_TRUE(mid.ok()) << mid.error.message;
        EXPECT_TRUE(mid.value->interpolated);
        EXPECT_GE(mid.value->pose.yaw_deg, 0.0);
        EXPECT_LT(mid.value->pose.yaw_deg, 360.0);
        EXPECT_LT(angularDistanceDeg(mid.value->pose.yaw_deg, 0.0), 1e-6);
    }
}

TEST(TelemetryBufferTest, RejectsStaleQueriesBeforeAndAfterWindow) {
    sar::bridge::TelemetryBuffer buffer(16, 500);
    EXPECT_EQ(buffer.maxStalenessMs(), 500);

    buffer.recordGlobalPosition(1000, 1000, 40.9050, 29.2770, 30.0);
    buffer.recordAttitude(1000, 1000, 0.0, 0.0, 90.0);
    buffer.recordGlobalPosition(1100, 1100, 40.9060, 29.2780, 32.0);
    buffer.recordAttitude(1100, 1100, 0.0, 0.0, 100.0);

    // Negative timestamp rejected
    EXPECT_FALSE(buffer.queryPoseAt(-1).ok());

    // After window (> 500 ms after last sample)
    {
        const auto after = buffer.queryPoseAt(1700);
        EXPECT_FALSE(after.ok());
        EXPECT_EQ(after.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    // Before window (> 500 ms before first sample)
    {
        const auto before = buffer.queryPoseAt(400);
        EXPECT_FALSE(before.ok());
        EXPECT_EQ(before.error.code, sar::ErrorCode::InvalidFieldValue);
    }

    // Edge clamping within staleness window (t=1300 -> age=200 <= 500)
    {
        const auto clamped_after = buffer.queryPoseAt(1300);
        ASSERT_TRUE(clamped_after.ok()) << clamped_after.error.message;
        EXPECT_FALSE(clamped_after.value->interpolated);
        EXPECT_EQ(clamped_after.value->nearest_sample_age_ms, 200);
        EXPECT_EQ(clamped_after.value->bracket_span_ms, 0);
        EXPECT_DOUBLE_EQ(clamped_after.value->pose.lat_deg, 40.9060);
        EXPECT_DOUBLE_EQ(clamped_after.value->pose.yaw_deg, 100.0);
    }

    {
        const auto clamped_before = buffer.queryPoseAt(600);
        ASSERT_TRUE(clamped_before.ok()) << clamped_before.error.message;
        EXPECT_FALSE(clamped_before.value->interpolated);
        EXPECT_EQ(clamped_before.value->nearest_sample_age_ms, 400);
        EXPECT_EQ(clamped_before.value->bracket_span_ms, 0);
        EXPECT_DOUBLE_EQ(clamped_before.value->pose.lat_deg, 40.9050);
        EXPECT_DOUBLE_EQ(clamped_before.value->pose.yaw_deg, 90.0);
    }

    // Large gap [1000, 3000] midpoint t=2000 -> nearest_age=1000 > 500 -> rejected
    {
        sar::bridge::TelemetryBuffer gap_buffer(16, 500);
        gap_buffer.recordGlobalPosition(1000, 1000, 40.9050, 29.2770, 30.0);
        gap_buffer.recordAttitude(1000, 1000, 0.0, 0.0, 90.0);
        gap_buffer.recordGlobalPosition(3000, 3000, 40.9070, 29.2790, 35.0);
        gap_buffer.recordAttitude(3000, 3000, 0.0, 0.0, 110.0);

        const auto gap_mid = gap_buffer.queryPoseAt(2000);
        EXPECT_FALSE(gap_mid.ok());
        EXPECT_EQ(gap_mid.error.code, sar::ErrorCode::InvalidFieldValue);

        // Near one bracket end (t=1200 -> nearest_age=200 <= 500) succeeds
        const auto gap_near = gap_buffer.queryPoseAt(1200);
        ASSERT_TRUE(gap_near.ok()) << gap_near.error.message;
        EXPECT_TRUE(gap_near.value->interpolated);
        EXPECT_EQ(gap_near.value->nearest_sample_age_ms, 200);
        EXPECT_EQ(gap_near.value->bracket_span_ms, 2000);
    }
}

TEST(TelemetryBufferTest, EnforcesRingCapacityAndRejectsInvalidInputs) {
    sar::bridge::TelemetryBuffer buffer(4, 500);

    for (int i = 0; i < 6; ++i) {
        const std::int64_t ts = 1000 + i * 100;
        buffer.recordGlobalPosition(ts, static_cast<std::uint32_t>(ts),
                                    40.9000 + i * 0.001, 29.2700 + i * 0.001,
                                    20.0 + i);
        buffer.recordAttitude(ts, static_cast<std::uint32_t>(ts),
                              0.0, 0.0, -30.0 + i * 10.0);
    }

    EXPECT_EQ(buffer.size(), 4U);

    // Oldest samples (1000, 1100) evicted; window starts at 1200.
    // Querying 1100 clamps to 1200 (interpolated=false, age=100).
    const auto clamped_old = buffer.queryPoseAt(1100);
    ASSERT_TRUE(clamped_old.ok()) << clamped_old.error.message;
    EXPECT_FALSE(clamped_old.value->interpolated);
    EXPECT_EQ(clamped_old.value->nearest_sample_age_ms, 100);
    EXPECT_DOUBLE_EQ(clamped_old.value->pose.rel_alt_m, 22.0);
    EXPECT_DOUBLE_EQ(clamped_old.value->pose.yaw_deg, 350.0);

    // Invalid inputs must be ignored without corrupting ring state
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double inf_val = std::numeric_limits<double>::infinity();

    buffer.recordGlobalPosition(-5, 0, 40.9, 29.2, 10.0);
    buffer.recordGlobalPosition(1600, 1600, nan_val, 29.2, 10.0);
    buffer.recordGlobalPosition(1600, 1600, 40.9, inf_val, 10.0);
    buffer.recordGlobalPosition(1600, 1600, 95.0, 29.2, 10.0);
    buffer.recordGlobalPosition(1600, 1600, -91.0, 29.2, 10.0);
    buffer.recordGlobalPosition(1600, 1600, 40.9, 181.0, 10.0);
    buffer.recordGlobalPosition(1600, 1600, 40.9, -181.0, 10.0);
    buffer.recordGlobalPosition(1600, 1600, 40.9, 29.2, 10.0, inf_val);

    buffer.recordAttitude(-1, 0, 0.0, 0.0, 10.0);
    buffer.recordAttitude(1600, 1600, nan_val, 0.0, 10.0);
    buffer.recordAttitude(1600, 1600, 0.0, inf_val, 10.0);
    buffer.recordAttitude(1600, 1600, 0.0, 0.0, nan_val);

    // Out-of-order timestamp (< back 1500) must not break monotonic order
    buffer.recordGlobalPosition(1350, 1350, 41.0, 30.0, 99.0);
    buffer.recordAttitude(1350, 1350, 10.0, 10.0, 180.0);

    EXPECT_EQ(buffer.size(), 4U);
    const auto latest = buffer.queryPoseAt(1500);
    ASSERT_TRUE(latest.ok()) << latest.error.message;
    EXPECT_DOUBLE_EQ(latest.value->pose.rel_alt_m, 25.0);
    EXPECT_DOUBLE_EQ(latest.value->pose.yaw_deg, 20.0);

    // Zero capacity / staleness normalized to >= 1
    sar::bridge::TelemetryBuffer min_buffer(0, 0);
    EXPECT_EQ(min_buffer.maxStalenessMs(), 1);
    min_buffer.recordGlobalPosition(100, 100, 40.0, 29.0, 10.0);
    min_buffer.recordAttitude(100, 100, 0.0, 0.0, 725.0);
    min_buffer.recordGlobalPosition(200, 200, 40.1, 29.1, 12.0);
    EXPECT_EQ(min_buffer.size(), 1U);
    const auto min_res = min_buffer.queryPoseAt(200);
    ASSERT_TRUE(min_res.ok());
    EXPECT_DOUBLE_EQ(min_res.value->pose.yaw_deg, 5.0); // 725 mod 360 = 5
}

} // namespace
