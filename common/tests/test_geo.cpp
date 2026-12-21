#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

#include "sar_protocol/geo.hpp"

namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

sar::geo::VehiclePose makeHoverPose(double yaw_deg = 0.0,
                                    double roll_deg = 0.0,
                                    double pitch_deg = 0.0,
                                    double alt_m = 30.0) {
    return sar::geo::VehiclePose{
        .lat_deg = 40.912345,
        .lon_deg = 29.184321,
        .rel_alt_m = alt_m,
        .yaw_deg = yaw_deg,
        .roll_deg = roll_deg,
        .pitch_deg = pitch_deg,
    };
}

TEST(GeoTest, NadirCenterPixelMatchesVehicleGps) {
    const auto pose = makeHoverPose(0.0, 0.0, 0.0, 30.0);
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::CameraMount mount{
        .pitch_deg = -90.0,
        .roll_deg = 0.0,
        .yaw_deg = 0.0,
        .frame = sar::geo::MountFrame::BodyFixed,
    };
    const sar::geo::PixelPoint center{640.0, 360.0};

    const auto res = sar::geo::projectPixelToGround(pose, cam, mount, center);
    ASSERT_TRUE(res.ok()) << res.error.message;

    const auto dist = sar::geo::haversineDistanceMeters(
        sar::geo::GeoPoint{pose.lat_deg, pose.lon_deg}, *res.value);
    ASSERT_TRUE(dist.ok());
    EXPECT_LT(*dist.value, 1e-6);
}

TEST(GeoTest, CardinalHeadingsProjectImageTopToForward) {
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::CameraMount mount{
        .pitch_deg = -90.0,
        .roll_deg = 0.0,
        .yaw_deg = 0.0,
        .frame = sar::geo::MountFrame::BodyFixed,
    };
    const sar::geo::PixelPoint top_center{640.0, 120.0};
    const auto origin = sar::geo::GeoPoint{40.912345, 29.184321};

    // Yaw 0 deg (North) -> top pixel lands North of drone
    const auto north_res = sar::geo::projectPixelToGround(makeHoverPose(0.0), cam, mount, top_center);
    ASSERT_TRUE(north_res.ok());
    EXPECT_GT(north_res.value->lat_deg, origin.lat_deg);
    EXPECT_NEAR(north_res.value->lon_deg, origin.lon_deg, 1e-9);

    // Yaw 90 deg (East) -> top pixel lands East of drone
    const auto east_res = sar::geo::projectPixelToGround(makeHoverPose(90.0), cam, mount, top_center);
    ASSERT_TRUE(east_res.ok());
    EXPECT_NEAR(east_res.value->lat_deg, origin.lat_deg, 1e-9);
    EXPECT_GT(east_res.value->lon_deg, origin.lon_deg);

    // Yaw 180 deg (South) -> top pixel lands South of drone
    const auto south_res = sar::geo::projectPixelToGround(makeHoverPose(180.0), cam, mount, top_center);
    ASSERT_TRUE(south_res.ok());
    EXPECT_LT(south_res.value->lat_deg, origin.lat_deg);
    EXPECT_NEAR(south_res.value->lon_deg, origin.lon_deg, 1e-9);

    // Yaw 270 deg and -90 deg (West) -> identical West point
    const auto west_270 = sar::geo::projectPixelToGround(makeHoverPose(270.0), cam, mount, top_center);
    const auto west_m90 = sar::geo::projectPixelToGround(makeHoverPose(-90.0), cam, mount, top_center);
    ASSERT_TRUE(west_270.ok());
    ASSERT_TRUE(west_m90.ok());
    EXPECT_LT(west_270.value->lon_deg, origin.lon_deg);
    EXPECT_NEAR(west_270.value->lat_deg, origin.lat_deg, 1e-9);
    EXPECT_NEAR(west_270.value->lat_deg, west_m90.value->lat_deg, 1e-12);
    EXPECT_NEAR(west_270.value->lon_deg, west_m90.value->lon_deg, 1e-12);

    // Verify yaw normalization helper
    EXPECT_DOUBLE_EQ(sar::geo::normalizeYawDeg(-90.0), 270.0);
    EXPECT_DOUBLE_EQ(sar::geo::normalizeYawDeg(360.0), 0.0);

    // Verify bboxGroundPixel computes bottom-center
    const auto px = sar::geo::bboxGroundPixel(sar::geo::NormalizedBbox{0.25, 0.25, 0.5, 0.5}, cam);
    EXPECT_DOUBLE_EQ(px.u_px, 640.0);
    EXPECT_DOUBLE_EQ(px.v_px, 540.0);
}

TEST(GeoTest, AngledNoseMountAnalyticalPitchMinus75AndMinus15) {
    const auto pose = makeHoverPose(0.0, 0.0, 0.0, 20.0);
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::PixelPoint center{640.0, 360.0};
    const sar::geo::GeoPoint origin{pose.lat_deg, pose.lon_deg};

    // -75 deg: 15 deg forward from nadir -> North offset = h * tan(15 deg)
    const sar::geo::CameraMount m75{.pitch_deg = -75.0, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const auto r75 = sar::geo::projectPixelToGround(pose, cam, m75, center);
    ASSERT_TRUE(r75.ok());
    const auto expected_75 = sar::geo::offsetMetersToGeo(origin, 20.0 * std::tan(15.0 * kDegToRad), 0.0);
    ASSERT_TRUE(expected_75.ok());
    const auto err_75 = sar::geo::haversineDistanceMeters(*r75.value, *expected_75.value);
    ASSERT_TRUE(err_75.ok());
    EXPECT_LT(*err_75.value, 1e-5);

    // -15 deg: 15 deg below horizon -> North offset = h / tan(15 deg)
    const sar::geo::CameraMount m15{.pitch_deg = -15.0, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const auto r15 = sar::geo::projectPixelToGround(pose, cam, m15, center);
    ASSERT_TRUE(r15.ok());
    const auto expected_15 = sar::geo::offsetMetersToGeo(origin, 20.0 / std::tan(15.0 * kDegToRad), 0.0);
    ASSERT_TRUE(expected_15.ok());
    const auto err_15 = sar::geo::haversineDistanceMeters(*r15.value, *expected_15.value);
    ASSERT_TRUE(err_15.ok());
    EXPECT_LT(*err_15.value, 1e-4);
}

TEST(GeoTest, TwoAxisRollOffsetShiftsRayLaterally) {
    const auto pose = makeHoverPose(0.0, 0.0, 0.0, 20.0);
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::PixelPoint center{640.0, 360.0};
    const sar::geo::GeoPoint origin{pose.lat_deg, pose.lon_deg};

    // Positive mount roll (+15 deg) tilts nadir belly camera West (-East)
    const sar::geo::CameraMount m_pos{.pitch_deg = -90.0, .roll_deg = 15.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const auto r_pos = sar::geo::projectPixelToGround(pose, cam, m_pos, center);
    ASSERT_TRUE(r_pos.ok());
    const auto expected_west = sar::geo::offsetMetersToGeo(origin, 0.0, -20.0 * std::tan(15.0 * kDegToRad));
    ASSERT_TRUE(expected_west.ok());
    EXPECT_LT(*sar::geo::haversineDistanceMeters(*r_pos.value, *expected_west.value).value, 1e-5);

    // Negative mount roll (-15 deg) tilts nadir belly camera East (+East)
    const sar::geo::CameraMount m_neg{.pitch_deg = -90.0, .roll_deg = -15.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const auto r_neg = sar::geo::projectPixelToGround(pose, cam, m_neg, center);
    ASSERT_TRUE(r_neg.ok());
    const auto expected_east = sar::geo::offsetMetersToGeo(origin, 0.0, 20.0 * std::tan(15.0 * kDegToRad));
    ASSERT_TRUE(expected_east.ok());
    EXPECT_LT(*sar::geo::haversineDistanceMeters(*r_neg.value, *expected_east.value).value, 1e-5);
}

TEST(GeoTest, EarthStabilizedGimbalInvariantUnderVehicleBanking) {
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::PixelPoint center{640.0, 360.0};

    const auto level_pose = makeHoverPose(45.0, 0.0, 0.0, 30.0);
    const auto banked_pose = makeHoverPose(45.0, 30.0, -25.0, 30.0);

    const sar::geo::CameraMount gimbal_mount{
        .pitch_deg = -75.0,
        .roll_deg = 5.0,
        .yaw_deg = 0.0,
        .frame = sar::geo::MountFrame::EarthStabilized,
    };

    const auto g_level = sar::geo::projectPixelToGround(level_pose, cam, gimbal_mount, center);
    const auto g_banked = sar::geo::projectPixelToGround(banked_pose, cam, gimbal_mount, center);
    ASSERT_TRUE(g_level.ok());
    ASSERT_TRUE(g_banked.ok());

    const auto gimbal_diff = sar::geo::haversineDistanceMeters(*g_level.value, *g_banked.value);
    ASSERT_TRUE(gimbal_diff.ok());
    EXPECT_LT(*gimbal_diff.value, 1e-6);

    // Contrast: BodyFixed + AttitudeCompensated shifts significantly under same banking
    const sar::geo::CameraMount body_mount{
        .pitch_deg = -75.0,
        .roll_deg = 5.0,
        .yaw_deg = 0.0,
        .frame = sar::geo::MountFrame::BodyFixed,
    };
    const auto b_level = sar::geo::projectPixelToGround(level_pose, cam, body_mount, center, sar::geo::ProjectionMode::AttitudeCompensated);
    const auto b_banked = sar::geo::projectPixelToGround(banked_pose, cam, body_mount, center, sar::geo::ProjectionMode::AttitudeCompensated);
    ASSERT_TRUE(b_level.ok());
    ASSERT_TRUE(b_banked.ok());
    const auto body_shift = sar::geo::haversineDistanceMeters(*b_level.value, *b_banked.value);
    ASSERT_TRUE(body_shift.ok());
    EXPECT_GT(*body_shift.value, 5.0);
}

TEST(GeoTest, LevelVehicleIgnoresVehicleRollPitch) {
    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::CameraMount mount{.pitch_deg = -75.0, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const sar::geo::PixelPoint center{640.0, 360.0};

    const auto level_pose = makeHoverPose(0.0, 0.0, 0.0, 25.0);
    const auto tilted_pose = makeHoverPose(0.0, 12.0, -10.0, 25.0);

    const auto r_level = sar::geo::projectPixelToGround(level_pose, cam, mount, center, sar::geo::ProjectionMode::LevelVehicle);
    const auto r_tilted_ignored = sar::geo::projectPixelToGround(tilted_pose, cam, mount, center, sar::geo::ProjectionMode::LevelVehicle);
    ASSERT_TRUE(r_level.ok());
    ASSERT_TRUE(r_tilted_ignored.ok());
    EXPECT_LT(*sar::geo::haversineDistanceMeters(*r_level.value, *r_tilted_ignored.value).value, 1e-6);

    const auto r_tilted_comp = sar::geo::projectPixelToGround(tilted_pose, cam, mount, center, sar::geo::ProjectionMode::AttitudeCompensated);
    ASSERT_TRUE(r_tilted_comp.ok());
    EXPECT_GT(*sar::geo::haversineDistanceMeters(*r_level.value, *r_tilted_comp.value).value, 1.0);
}

TEST(GeoTest, WideAngleTopPixelRayAboveHorizonRejected) {
    const auto pose = makeHoverPose(0.0, 0.0, 0.0, 30.0);
    const sar::geo::CameraIntrinsics cam{}; // vfov = 67 deg -> half-vfov = 33.5 deg
    const sar::geo::CameraMount mount{.pitch_deg = -15.0, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const sar::geo::PixelPoint top_edge{640.0, 0.0}; // points +18.5 deg above horizon

    const auto res = sar::geo::projectPixelToGround(pose, cam, mount, top_edge);
    EXPECT_FALSE(res.ok());
    EXPECT_EQ(res.error.code, sar::ErrorCode::RayAboveHorizon);
}

TEST(GeoTest, ShallowRayBeyondMaxGroundRangeRejected) {
    const auto pose = makeHoverPose(0.0, 0.0, 0.0, 100.0);
    const sar::geo::CameraIntrinsics cam{};
    // pitch = -3.44 deg -> sin(3.44 deg) ~= 0.06 > 0.05 (passes horizon guard, horizontal range ~= 1664 m > 1000 m)
    const sar::geo::CameraMount mount{.pitch_deg = -3.44, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::BodyFixed};
    const sar::geo::PixelPoint center{640.0, 360.0};

    const auto res = sar::geo::projectPixelToGround(pose, cam, mount, center, sar::geo::ProjectionMode::AttitudeCompensated, 1000.0);
    EXPECT_FALSE(res.ok());
    EXPECT_EQ(res.error.code, sar::ErrorCode::GroundRangeExceeded);
}

TEST(GeoTest, AntimeridianLongitudeWrapAndInvalidInputs) {
    const sar::geo::GeoPoint near_dateline{0.0, 179.9999};
    const auto wrapped = sar::geo::offsetMetersToGeo(near_dateline, 0.0, 100.0);
    ASSERT_TRUE(wrapped.ok());
    EXPECT_GE(wrapped.value->lon_deg, -180.0);
    EXPECT_LT(wrapped.value->lon_deg, -179.0);

    const sar::geo::CameraIntrinsics cam{};
    const sar::geo::CameraMount mount{};
    const sar::geo::PixelPoint center{640.0, 360.0};

    EXPECT_EQ(sar::geo::projectPixelToGround(makeHoverPose(0.0, 0.0, 0.0, 0.0), cam, mount, center).error.code,
              sar::ErrorCode::InvalidAltitude);
    EXPECT_EQ(sar::geo::projectPixelToGround(makeHoverPose(0.0, 0.0, 0.0, -5.0), cam, mount, center).error.code,
              sar::ErrorCode::InvalidAltitude);

    auto polar_pose = makeHoverPose();
    polar_pose.lat_deg = 89.95;
    EXPECT_EQ(sar::geo::projectPixelToGround(polar_pose, cam, mount, center).error.code,
              sar::ErrorCode::InvalidCoordinate);

    auto nan_pose = makeHoverPose();
    nan_pose.lat_deg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(sar::geo::projectPixelToGround(nan_pose, cam, mount, center).error.code,
              sar::ErrorCode::InvalidCoordinate);

    sar::geo::CameraIntrinsics bad_cam = cam;
    bad_cam.width_px = 0;
    EXPECT_EQ(sar::geo::projectPixelToGround(makeHoverPose(), bad_cam, mount, center).error.code,
              sar::ErrorCode::InvalidCameraIntrinsics);

    sar::geo::CameraMount bad_mount = mount;
    bad_mount.pitch_deg = -100.0;
    EXPECT_EQ(sar::geo::projectPixelToGround(makeHoverPose(), cam, bad_mount, center).error.code,
              sar::ErrorCode::InvalidCameraMount);
}

TEST(GeoTest, HaversineOneDegreeLatitudeReference) {
    const sar::geo::GeoPoint p1{40.0, 29.0};
    const sar::geo::GeoPoint p2{41.0, 29.0};
    const auto dist = sar::geo::haversineDistanceMeters(p1, p2);
    ASSERT_TRUE(dist.ok());
    EXPECT_NEAR(*dist.value, 111194.9, 10.0);
}

} // namespace
