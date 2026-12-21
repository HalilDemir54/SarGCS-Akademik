#include <gtest/gtest.h>

#include "sar_protocol/error.hpp"
#include "sar_protocol/types.hpp"

namespace {

TEST(TypesSmokeTest, ResultOkAndErrorHelpers) {
    const auto ok_res = sar::Result<int>::makeOk(42);
    EXPECT_TRUE(ok_res.ok());
    EXPECT_TRUE(static_cast<bool>(ok_res));
    ASSERT_TRUE(ok_res.value.has_value());
    EXPECT_EQ(*ok_res.value, 42);
    EXPECT_EQ(ok_res.error.code, sar::ErrorCode::Ok);

    const auto err_res = sar::Result<int>::makeErr(sar::ErrorCode::InvalidCameraMount, "bad pitch");
    EXPECT_FALSE(err_res.ok());
    EXPECT_FALSE(static_cast<bool>(err_res));
    EXPECT_FALSE(err_res.value.has_value());
    EXPECT_EQ(err_res.error.code, sar::ErrorCode::InvalidCameraMount);
    EXPECT_EQ(err_res.error.message, "bad pitch");
}

TEST(TypesSmokeTest, DefaultPiCamera3WideAndMountValues) {
    const sar::geo::CameraIntrinsics cam{};
    EXPECT_EQ(cam.width_px, 1280);
    EXPECT_EQ(cam.height_px, 720);
    EXPECT_DOUBLE_EQ(cam.hfov_deg, 102.0);
    EXPECT_DOUBLE_EQ(cam.vfov_deg, 67.0);
    EXPECT_DOUBLE_EQ(cam.fx, 0.0);
    EXPECT_DOUBLE_EQ(cam.fy, 0.0);

    const sar::geo::CameraMount mount{};
    EXPECT_DOUBLE_EQ(mount.pitch_deg, -75.0);
    EXPECT_DOUBLE_EQ(mount.roll_deg, 0.0);
    EXPECT_DOUBLE_EQ(mount.yaw_deg, 0.0);
    EXPECT_EQ(mount.frame, sar::geo::MountFrame::BodyFixed);

    const sar::msg::VlmAssessment vlm{};
    EXPECT_TRUE(vlm.tibbi_tani_degildir);

    const sar::msg::DetectionEvent ev{};
    EXPECT_EQ(ev.geo_mode, sar::geo::ProjectionMode::AttitudeCompensated);
    EXPECT_EQ(ev.jpeg_size, 0U);
    EXPECT_FALSE(ev.target_lat.has_value());
    EXPECT_FALSE(ev.target_lon.has_value());
}

} // namespace
