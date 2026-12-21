#include <string>

#include <gtest/gtest.h>

#include "sar_protocol/messages.hpp"

namespace {

sar::msg::DetectionEvent makeSampleDetectionEvent() {
    sar::msg::DetectionEvent ev;
    ev.event_uuid = "550e8400-e29b-41d4-a716-446655440000";
    ev.track_id = 7;
    ev.ts_capture_ms = 1732030010000;
    ev.ts_send_ms = 1732030010120;
    ev.vehicle_lat = 40.912345;
    ev.vehicle_lon = 29.184321;
    ev.rel_alt_m = 25.4;
    ev.yaw_deg = 135.0;
    ev.roll_deg = 1.2;
    ev.pitch_deg = -2.5;
    ev.target_lat = 40.912398;
    ev.target_lon = 29.184375;
    ev.camera_mount = sar::geo::CameraMount{
        .pitch_deg = -75.0,
        .roll_deg = 2.0,
        .yaw_deg = 0.0,
        .frame = sar::geo::MountFrame::BodyFixed,
    };
    ev.confidence = 0.87;
    ev.bbox_norm = sar::geo::NormalizedBbox{0.42, 0.35, 0.08, 0.16};
    ev.geo_mode = sar::geo::ProjectionMode::AttitudeCompensated;
    ev.model_name = "yolo11n";
    ev.jpeg_size = 142300;
    ev.payload_sha256 = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";
    return ev;
}

TEST(MessagesTest, RoundTripsAllEightMessagesAndVlmAssessment) {
    // 1. TimeSyncReq
    {
        const sar::msg::TimeSyncReq req{.seq = 42, .t1_client_tx_ms = 1732030000100};
        const auto s = sar::msg::serializeTimeSyncReq(req);
        ASSERT_TRUE(s.ok()) << s.error.message;
        const auto d = sar::msg::deserializeTimeSyncReq(*s.value);
        ASSERT_TRUE(d.ok()) << d.error.message;
        EXPECT_EQ(d.value->seq, req.seq);
        EXPECT_EQ(d.value->t1_client_tx_ms, req.t1_client_tx_ms);
    }

    // 2. TimeSyncResp
    {
        const sar::msg::TimeSyncResp resp{
            .seq = 42, .t1_client_tx_ms = 100, .t2_server_rx_ms = 210, .t3_server_tx_ms = 211};
        const auto s = sar::msg::serializeTimeSyncResp(resp);
        ASSERT_TRUE(s.ok());
        const auto d = sar::msg::deserializeTimeSyncResp(*s.value);
        ASSERT_TRUE(d.ok());
        EXPECT_EQ(d.value->t2_server_rx_ms, 210);
        EXPECT_EQ(d.value->t3_server_tx_ms, 211);
    }

    // 3. DetectionEvent (with and without optional target_lat/lon)
    {
        auto ev = makeSampleDetectionEvent();
        const auto s = sar::msg::serializeDetectionEvent(ev);
        ASSERT_TRUE(s.ok()) << s.error.message;
        const auto d = sar::msg::deserializeDetectionEvent(*s.value, ev.jpeg_size);
        ASSERT_TRUE(d.ok()) << d.error.message;
        EXPECT_EQ(d.value->event_uuid, ev.event_uuid);
        EXPECT_EQ(d.value->track_id, 7U);
        EXPECT_DOUBLE_EQ(d.value->vehicle_lat, ev.vehicle_lat);
        ASSERT_TRUE(d.value->target_lat.has_value());
        ASSERT_TRUE(d.value->target_lon.has_value());
        EXPECT_DOUBLE_EQ(*d.value->target_lat, *ev.target_lat);
        EXPECT_DOUBLE_EQ(d.value->camera_mount.pitch_deg, -75.0);
        EXPECT_DOUBLE_EQ(d.value->camera_mount.roll_deg, 2.0);
        EXPECT_EQ(d.value->camera_mount.frame, sar::geo::MountFrame::BodyFixed);
        EXPECT_EQ(d.value->jpeg_size, 142300U);

        // Without optional target_lat/lon and with EarthStabilized + LevelVehicle
        ev.target_lat.reset();
        ev.target_lon.reset();
        ev.camera_mount.frame = sar::geo::MountFrame::EarthStabilized;
        ev.geo_mode = sar::geo::ProjectionMode::LevelVehicle;
        ev.jpeg_size = 0;
        ev.payload_sha256.clear();
        const auto s2 = sar::msg::serializeDetectionEvent(ev);
        ASSERT_TRUE(s2.ok());
        const auto d2 = sar::msg::deserializeDetectionEvent(*s2.value, 0);
        ASSERT_TRUE(d2.ok()) << d2.error.message;
        EXPECT_FALSE(d2.value->target_lat.has_value());
        EXPECT_EQ(d2.value->camera_mount.frame, sar::geo::MountFrame::EarthStabilized);
        EXPECT_EQ(d2.value->geo_mode, sar::geo::ProjectionMode::LevelVehicle);
    }

    // 4. DetectionAck
    {
        const sar::msg::DetectionAck ack{
            .event_uuid = "id-1",
            .status = sar::msg::DetectionAckStatus::DuplicateAck,
            .gcs_rx_ms = 999,
            .error_code = "",
            .message = "duplicate",
        };
        const auto s = sar::msg::serializeDetectionAck(ack);
        ASSERT_TRUE(s.ok());
        const auto d = sar::msg::deserializeDetectionAck(*s.value);
        ASSERT_TRUE(d.ok());
        EXPECT_EQ(d.value->status, sar::msg::DetectionAckStatus::DuplicateAck);
        EXPECT_EQ(d.value->message, "duplicate");
    }

    // 5. PiHealth
    {
        const sar::msg::PiHealth health{
            .ts_ms = 1732030015000,
            .fps = 22.4,
            .cpu_temp_c = 58.2,
            .cpu_load_pct = 64.0,
            .mem_pct = 48.5,
            .unsynced_count = 3,
            .wifi_rssi_dbm = -62,
            .camera_ok = true,
            .mavlink_ok = true,
            .active_model = "yolo11n",
            .dedup_radius_m = 5.0,
            .camera_mount = sar::geo::CameraMount{.pitch_deg = -15.0, .roll_deg = 0.0, .yaw_deg = 0.0, .frame = sar::geo::MountFrame::EarthYawStabilized},
        };
        const auto s = sar::msg::serializePiHealth(health);
        ASSERT_TRUE(s.ok());
        const auto d = sar::msg::deserializePiHealth(*s.value);
        ASSERT_TRUE(d.ok()) << d.error.message;
        EXPECT_DOUBLE_EQ(d.value->fps, 22.4);
        EXPECT_EQ(d.value->camera_mount.frame, sar::geo::MountFrame::EarthYawStabilized);
        EXPECT_DOUBLE_EQ(d.value->camera_mount.pitch_deg, -15.0);
    }

    // 6. VisionCmd (SET_CAMERA_MOUNT & empty params_json)
    {
        const sar::msg::VisionCmd cmd{
            .cmd_id = "7c9e6679-7425-40de-944b-e07fc1f90ae7",
            .action = sar::msg::VisionCmdAction::SetCameraMount,
            .params_json = R"({"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"})",
        };
        const auto s = sar::msg::serializeVisionCmd(cmd);
        ASSERT_TRUE(s.ok()) << s.error.message;
        const auto d = sar::msg::deserializeVisionCmd(*s.value);
        ASSERT_TRUE(d.ok()) << d.error.message;
        EXPECT_EQ(d.value->action, sar::msg::VisionCmdAction::SetCameraMount);

        const sar::msg::VisionCmd empty_params{
            .cmd_id = "cmd-pause",
            .action = sar::msg::VisionCmdAction::Pause,
            .params_json = "",
        };
        const auto s_empty = sar::msg::serializeVisionCmd(empty_params);
        ASSERT_TRUE(s_empty.ok()) << s_empty.error.message;
        const auto d_empty = sar::msg::deserializeVisionCmd(*s_empty.value);
        ASSERT_TRUE(d_empty.ok()) << d_empty.error.message;
        EXPECT_EQ(d_empty.value->params_json, "{}");
    }

    // 7. VisionCmdAck
    {
        const sar::msg::VisionCmdAck ack{.cmd_id = "cmd-1", .accepted = true, .message = "Applied"};
        const auto s = sar::msg::serializeVisionCmdAck(ack);
        ASSERT_TRUE(s.ok());
        const auto d = sar::msg::deserializeVisionCmdAck(*s.value);
        ASSERT_TRUE(d.ok());
        EXPECT_TRUE(d.value->accepted);
    }

    // 8. ErrorFrame
    {
        const sar::msg::ErrorFrame ef{.code = "INVALID_JSON", .message = "Missing field", .ref_id = "ev-1"};
        const auto s = sar::msg::serializeErrorFrame(ef);
        ASSERT_TRUE(s.ok());
        const auto d = sar::msg::deserializeErrorFrame(*s.value);
        ASSERT_TRUE(d.ok());
        EXPECT_EQ(d.value->code, "INVALID_JSON");
        EXPECT_EQ(d.value->ref_id, "ev-1");
    }

    // 9. VlmAssessment
    {
        const sar::msg::VlmAssessment vlm{
            .pozisyon = "yatiyor",
            .hareket_ipucu = "belirsiz",
            .gorunur_yaralanma = "yok",
            .yaralanma_notu = "Belirgin yara yok.",
            .cevre_enkaz = "Taslik zemin.",
            .ozet = "Yerde yatan bir kisi.",
            .tibbi_tani_degildir = true,
        };
        const auto s = sar::msg::serializeVlmAssessment(vlm);
        ASSERT_TRUE(s.ok()) << s.error.message;
        const auto d = sar::msg::deserializeVlmAssessment(*s.value);
        ASSERT_TRUE(d.ok()) << d.error.message;
        EXPECT_EQ(d.value->pozisyon, "yatiyor");
        EXPECT_TRUE(d.value->tibbi_tani_degildir);
    }
}

TEST(MessagesTest, RejectsMissingFieldsAndWrongJsonTypes) {
    // Malformed JSON never throws
    EXPECT_EQ(sar::msg::deserializeTimeSyncReq("{bad json").error.code, sar::ErrorCode::InvalidJson);

    // Missing required field
    EXPECT_EQ(sar::msg::deserializeTimeSyncReq(R"({"seq":1})").error.code,
              sar::ErrorCode::MissingRequiredField);

    // Wrong JSON type ("vehicle_lat": "40" string instead of number)
    const std::string wrong_lat_type = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":"40.0","vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,
      "camera_mount":{"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"},
      "confidence":0.9,"bbox_norm":[0.1,0.1,0.2,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":""
    })";
    const auto wrong_type_res = sar::msg::deserializeDetectionEvent(wrong_lat_type, 0);
    EXPECT_FALSE(wrong_type_res.ok());
    EXPECT_EQ(wrong_type_res.error.code, sar::ErrorCode::InvalidFieldValue);

    // Missing camera_mount
    const std::string missing_mount = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":40.0,"vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,
      "confidence":0.9,"bbox_norm":[0.1,0.1,0.2,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":""
    })";
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(missing_mount, 0).error.code,
              sar::ErrorCode::MissingRequiredField);
}

TEST(MessagesTest, RejectsOutOfRangeValuesPayloadMismatchAndInvalidVlmDisclaimer) {
    const auto base = makeSampleDetectionEvent();
    const auto base_json = sar::msg::serializeDetectionEvent(base);
    ASSERT_TRUE(base_json.ok());

    // Payload size mismatch
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(*base_json.value, 999).error.code,
              sar::ErrorCode::PayloadSizeMismatch);

    // Out of range confidence = 1.5
    auto bad_conf = base;
    bad_conf.confidence = 1.5;
    EXPECT_FALSE(sar::msg::serializeDetectionEvent(bad_conf).ok());

    // bbox_norm wrong length (3) and overflow (x + w > 1.0)
    const std::string short_bbox = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":40.0,"vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,
      "camera_mount":{"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"},
      "confidence":0.9,"bbox_norm":[0.1,0.1,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":""
    })";
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(short_bbox, 0).error.code,
              sar::ErrorCode::InvalidFieldValue);

    const std::string overflow_bbox = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":40.0,"vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,
      "camera_mount":{"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"},
      "confidence":0.9,"bbox_norm":[0.8,0.1,0.3,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":""
    })";
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(overflow_bbox, 0).error.code,
              sar::ErrorCode::InvalidFieldValue);

    // Mismatched optional target_lat without target_lon
    const std::string half_target = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":40.0,"vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,"target_lat":40.1,
      "camera_mount":{"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"},
      "confidence":0.9,"bbox_norm":[0.1,0.1,0.2,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":""
    })";
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(half_target, 0).error.code,
              sar::ErrorCode::InvalidFieldValue);

    // Invalid payload_sha256 (wrong length / non-hex)
    const std::string bad_sha = R"({
      "event_uuid":"u1","track_id":1,"ts_capture_ms":10,"ts_send_ms":11,
      "vehicle_lat":40.0,"vehicle_lon":29.0,"rel_alt_m":20.0,
      "yaw_deg":0.0,"roll_deg":0.0,"pitch_deg":0.0,
      "camera_mount":{"pitch_deg":-75.0,"roll_deg":0.0,"yaw_deg":0.0,"frame":"body_fixed"},
      "confidence":0.9,"bbox_norm":[0.1,0.1,0.2,0.2],"geo_mode":"attitude_compensated",
      "model_name":"yolo11n","jpeg_size":0,"payload_sha256":"xyz123"
    })";
    EXPECT_EQ(sar::msg::deserializeDetectionEvent(bad_sha, 0).error.code,
              sar::ErrorCode::InvalidFieldValue);

    // VLM tibbi_tani_degildir: false rejected
    const std::string bad_vlm = R"({
      "pozisyon":"yatiyor","hareket_ipucu":"yok","gorunur_yaralanma":"yok",
      "yaralanma_notu":"","cevre_enkaz":"","ozet":"Test","tibbi_tani_degildir":false
    })";
    EXPECT_EQ(sar::msg::deserializeVlmAssessment(bad_vlm).error.code,
              sar::ErrorCode::InvalidFieldValue);
}

TEST(MessagesTest, IgnoresUnknownAdditiveFieldsForwardCompatibly) {
    const std::string future_req = R"({"seq":9,"t1_client_tx_ms":12345,"future_v2_flag":true,"extra":{"nested":1}})";
    const auto req = sar::msg::deserializeTimeSyncReq(future_req);
    ASSERT_TRUE(req.ok()) << req.error.message;
    EXPECT_EQ(req.value->seq, 9U);
    EXPECT_EQ(req.value->t1_client_tx_ms, 12345);

    const std::string future_vlm = R"({
      "pozisyon":"oturuyor","hareket_ipucu":"var","gorunur_yaralanma":"belirsiz",
      "yaralanma_notu":"Gorunum net degil.","cevre_enkaz":"Agaclik.",
      "ozet":"Oturan kisi.","tibbi_tani_degildir":true,"future_confidence_score":0.95
    })";
    const auto vlm = sar::msg::deserializeVlmAssessment(future_vlm);
    ASSERT_TRUE(vlm.ok()) << vlm.error.message;
    EXPECT_EQ(vlm.value->pozisyon, "oturuyor");
}

TEST(MessagesTest, RejectsInvalidUtf8InSerializeWithoutThrowing) {
    const sar::msg::ErrorFrame bad_ef{
        .code = "ERR",
        .message = "\xFF\xFE",
        .ref_id = "",
    };
    const auto ef_res = sar::msg::serializeErrorFrame(bad_ef);
    EXPECT_FALSE(ef_res.ok());
    EXPECT_EQ(ef_res.error.code, sar::ErrorCode::InvalidJson);

    const sar::msg::VlmAssessment bad_vlm{
        .pozisyon = "yatiyor",
        .hareket_ipucu = "yok",
        .gorunur_yaralanma = "yok",
        .yaralanma_notu = "",
        .cevre_enkaz = "",
        .ozet = "\xC3\x28",
        .tibbi_tani_degildir = true,
    };
    const auto vlm_res = sar::msg::serializeVlmAssessment(bad_vlm);
    EXPECT_FALSE(vlm_res.ok());
    EXPECT_EQ(vlm_res.error.code, sar::ErrorCode::InvalidJson);
}

} // namespace
