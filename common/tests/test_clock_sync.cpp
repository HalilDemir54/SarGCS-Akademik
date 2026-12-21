#include <gtest/gtest.h>

#include "sar_protocol/clock_sync.hpp"

namespace {

TEST(ClockSyncTest, ComputesExactOffsetAndRtt) {
    // True offset = +2500 ms (GCS is 2500 ms ahead of Pi), symmetric 10 ms one-way latency (RTT = 20 ms)
    const auto sample = sar::time::computeClockSyncSample(1000, 3510, 3512, 1022);
    ASSERT_TRUE(sample.ok()) << sample.error.message;
    EXPECT_EQ(sample.value->rtt_ms, 20);
    EXPECT_EQ(sample.value->offset_ms, 2500);
}

TEST(ClockSyncTest, MedianFilterResistsSingleWifiJitterSpike) {
    sar::time::ClockSyncEstimator estimator(5);
    EXPECT_FALSE(estimator.estimatedOffsetMs().has_value());

    ASSERT_TRUE(estimator.addSample(1000, 3510, 3512, 1022).ok()); // offset 2500
    ASSERT_TRUE(estimator.addSample(2000, 4512, 4514, 2024).ok()); // offset 2501
    // Asymmetric 500 ms outbound jitter spike pushes sample offset higher
    ASSERT_TRUE(estimator.addSample(3000, 6010, 6012, 3022).ok()); // offset 3000
    ASSERT_TRUE(estimator.addSample(4000, 6508, 6510, 4020).ok()); // offset 2499
    ASSERT_TRUE(estimator.addSample(5000, 7510, 7512, 5022).ok()); // offset 2500

    EXPECT_EQ(estimator.sampleCount(), 5U);
    ASSERT_TRUE(estimator.estimatedOffsetMs().has_value());
    EXPECT_EQ(*estimator.estimatedOffsetMs(), 2500);
    EXPECT_EQ(estimator.toGcsTimestampMs(10000), 12500);

    // 6th sample evicts oldest and keeps rolling window <= 5
    ASSERT_TRUE(estimator.addSample(6000, 8510, 8512, 6022).ok());
    EXPECT_EQ(estimator.sampleCount(), 5U);

    estimator.reset();
    EXPECT_EQ(estimator.sampleCount(), 0U);
    EXPECT_FALSE(estimator.estimatedOffsetMs().has_value());
}

TEST(ClockSyncTest, RejectsNegativeRttAndInvalidServerTimestamps) {
    sar::time::ClockSyncEstimator estimator(5);

    // Server t3 < t2
    const auto bad_srv = estimator.addSample(1000, 3510, 3500, 1020);
    EXPECT_FALSE(bad_srv.ok());
    EXPECT_EQ(bad_srv.error.code, sar::ErrorCode::InvalidFieldValue);

    // Negative RTT: (t4 - t1) = 10, (t3 - t2) = 50 -> rtt = -40
    const auto neg_rtt = estimator.addSample(1000, 3500, 3550, 1010);
    EXPECT_FALSE(neg_rtt.ok());
    EXPECT_EQ(neg_rtt.error.code, sar::ErrorCode::InvalidFieldValue);

    EXPECT_EQ(estimator.sampleCount(), 0U);
}

} // namespace
