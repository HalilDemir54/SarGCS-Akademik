#include <limits>

#include <gtest/gtest.h>

#include "sar_protocol/geo.hpp"

namespace {

TEST(DedupTest, RegistersFirstCandidateAsTargetOne) {
    sar::geo::SpatialDeduplicator dedup(5.0);
    const sar::geo::GeoPoint p1{40.912345, 29.184321};

    const auto res = dedup.evaluateAndRegister(p1, 0.85);
    ASSERT_TRUE(res.ok()) << res.error.message;
    EXPECT_TRUE(res.value->is_new);
    EXPECT_EQ(res.value->target_id, 1U);
    EXPECT_DOUBLE_EQ(res.value->distance_m, 0.0);
    ASSERT_EQ(dedup.targets().size(), 1U);
    EXPECT_DOUBLE_EQ(dedup.targets()[0].best_confidence, 0.85);
}

TEST(DedupTest, DeduplicatesCandidateAt4Point99Meters) {
    sar::geo::SpatialDeduplicator dedup(5.0);
    const sar::geo::GeoPoint origin{40.912345, 29.184321};
    ASSERT_TRUE(dedup.evaluateAndRegister(origin, 0.80).ok());

    const auto near_pt = sar::geo::offsetMetersToGeo(origin, 4.99, 0.0);
    ASSERT_TRUE(near_pt.ok());

    const auto res = dedup.evaluateAndRegister(*near_pt.value, 0.70);
    ASSERT_TRUE(res.ok());
    EXPECT_FALSE(res.value->is_new);
    EXPECT_EQ(res.value->target_id, 1U);
    EXPECT_LE(res.value->distance_m, 5.0);
    EXPECT_GT(res.value->distance_m, 4.9);
    EXPECT_EQ(dedup.targets().size(), 1U);
}

TEST(DedupTest, CreatesSecondTargetAt5Point01Meters) {
    sar::geo::SpatialDeduplicator dedup(5.0);
    const sar::geo::GeoPoint origin{40.912345, 29.184321};
    ASSERT_TRUE(dedup.evaluateAndRegister(origin, 0.80).ok());

    const auto far_pt = sar::geo::offsetMetersToGeo(origin, 5.01, 0.0);
    ASSERT_TRUE(far_pt.ok());

    const auto res = dedup.evaluateAndRegister(*far_pt.value, 0.75);
    ASSERT_TRUE(res.ok());
    EXPECT_TRUE(res.value->is_new);
    EXPECT_EQ(res.value->target_id, 2U);
    EXPECT_EQ(dedup.targets().size(), 2U);
}

TEST(DedupTest, UpdatesTargetCoordinatesOnlyOnHigherConfidence) {
    sar::geo::SpatialDeduplicator dedup(5.0);
    const sar::geo::GeoPoint p1{40.912345, 29.184321};
    ASSERT_TRUE(dedup.evaluateAndRegister(p1, 0.75).ok());

    const auto p_low = sar::geo::offsetMetersToGeo(p1, 2.0, 0.0);
    ASSERT_TRUE(p_low.ok());
    ASSERT_TRUE(dedup.evaluateAndRegister(*p_low.value, 0.60).ok());
    EXPECT_DOUBLE_EQ(dedup.targets()[0].best_confidence, 0.75);
    EXPECT_DOUBLE_EQ(dedup.targets()[0].location.lat_deg, p1.lat_deg);

    const auto p_high = sar::geo::offsetMetersToGeo(p1, 1.5, 1.0);
    ASSERT_TRUE(p_high.ok());
    ASSERT_TRUE(dedup.evaluateAndRegister(*p_high.value, 0.92).ok());
    EXPECT_DOUBLE_EQ(dedup.targets()[0].best_confidence, 0.92);
    EXPECT_DOUBLE_EQ(dedup.targets()[0].location.lat_deg, p_high.value->lat_deg);
    EXPECT_DOUBLE_EQ(dedup.targets()[0].location.lon_deg, p_high.value->lon_deg);
}

TEST(DedupTest, SupportsRuntimeRadiusChangeClearAndRejectsInvalidInputs) {
    sar::geo::SpatialDeduplicator dedup(5.0);
    const sar::geo::GeoPoint origin{40.912345, 29.184321};
    ASSERT_TRUE(dedup.evaluateAndRegister(origin, 0.80).ok());

    ASSERT_TRUE(dedup.setRadiusMeters(10.0).ok());
    EXPECT_DOUBLE_EQ(dedup.radiusMeters(), 10.0);

    const auto seven_m = sar::geo::offsetMetersToGeo(origin, 7.0, 0.0);
    ASSERT_TRUE(seven_m.ok());
    const auto merged = dedup.evaluateAndRegister(*seven_m.value, 0.81);
    ASSERT_TRUE(merged.ok());
    EXPECT_FALSE(merged.value->is_new);
    EXPECT_EQ(merged.value->target_id, 1U);

    // Invalid radius changes keep previous valid radius
    EXPECT_EQ(dedup.setRadiusMeters(-1.0).error.code, sar::ErrorCode::InvalidFieldValue);
    EXPECT_EQ(dedup.setRadiusMeters(std::numeric_limits<double>::quiet_NaN()).error.code,
              sar::ErrorCode::InvalidFieldValue);
    EXPECT_DOUBLE_EQ(dedup.radiusMeters(), 10.0);

    // Invalid candidate confidence or coordinates
    EXPECT_EQ(dedup.evaluateAndRegister(origin, 1.2).error.code, sar::ErrorCode::InvalidFieldValue);
    EXPECT_EQ(dedup.evaluateAndRegister(sar::geo::GeoPoint{95.0, 29.0}, 0.8).error.code,
              sar::ErrorCode::InvalidCoordinate);

    dedup.clear();
    EXPECT_TRUE(dedup.targets().empty());
    const auto after_clear = dedup.evaluateAndRegister(origin, 0.8);
    ASSERT_TRUE(after_clear.ok());
    EXPECT_EQ(after_clear.value->target_id, 1U);
}

} // namespace
