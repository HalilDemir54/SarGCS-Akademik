# Implementation Todo Checklist: `gcs-sar-pins` (V1)

- **Spec:** [spec/SPEC-gcs-sar-pins.md](../spec/SPEC-gcs-sar-pins.md)
- **Plan:** [tasks/plan.md](./plan.md)
- **Branch:** `feat/gcs-sar-pins`

---

## Task 1: `SarDetectionStore` (`sar_types.hpp`, `sar_detection_store.{hpp,cpp}`) [Scope: L]
- **Dependencies:** `sar::protocol`, `SessionDatabase` patterns
- **Files:** `gcs_cpp/core/sar/{sar_types.hpp,sar_detection_store.hpp,sar_detection_store.cpp}`, `gcs_cpp/tests/test_sar_detection_store.cpp`, `gcs_cpp/CMakeLists.txt`
- **Acceptance Criteria:**
  - [x] SQLite WAL (`sar_detections.sqlite`) persists `sar_targets`, `sar_detections`, `sar_ground_truth`, `sar_pi_health` + re-seeds `SpatialDeduplicator` on re-open.
  - [x] Atomic `event_uuid` idempotency (`Accepted` / `DuplicateAck` / `Rejected + IDEMPOTENCY_CONFLICT`), traversal-safe `QSaveFile` JPEG persistence, and geo fallback (`pi5` -> `gcs_projected` -> `vehicle_fallback`).
  - [x] Operator verification, `VlmAssessment` update hook, GT Haversine KPI stats (`mean ± stddev`), and RFC-4180 formula-safe 4-file CSV export.
- **Verification:** Full MSVC build (`0` warnings) + `ctest --test-dir build --output-on-failure` (`99/99` passed; commit `9b644b9`, review APPROVED)

## Task 2: `SarBridgeServer` (`sar_bridge_server.{hpp,cpp}`) [Scope: M]
- **Dependencies:** Task 1
- **Files:** `gcs_cpp/core/sar/{sar_bridge_server.hpp,sar_bridge_server.cpp}`, `gcs_cpp/tests/test_sar_bridge_server.cpp`, `gcs_cpp/CMakeLists.txt`
- **Acceptance Criteria:**
  - [x] `QTcpServer` (`:14560`) decodes chunked/coalesced `SAR1` frames via `sar::wire::FrameDecoder`.
  - [x] Answers `TIME_SYNC_REQ`, verifies `payload_sha256`, ingests `DETECTION_EVENT` -> `DETECTION_ACK`, logs `PI_HEALTH`, handles `VISION_CMD`/`VISION_CMD_ACK` + 5 s timeout, and replaces stale peer on reconnect.
- **Verification:** Full MSVC build (`0` warnings) + `ctest --test-dir build --output-on-failure` (`102/102` passed; commit `bae1a0b`, review APPROVED)

## Task 3: `DetectionPinOverlay` & `PinPopupDialog` [Scope: L]
- **Dependencies:** Task 1
- **Files:** `gcs_cpp/ui/{detection_pin_overlay.{hpp,cpp},pin_popup_dialog.{hpp,cpp}}`, `gcs_cpp/tests/test_sar_ui.cpp`, `gcs_cpp/CMakeLists.txt`
- **Acceptance Criteria:**
  - [x] Monochrome `IMapOverlay` renders pin states (`Pending` / `Confirmed` / `FalsePositive`), GT markers/error lines, `<= 18 px` hit-test, and single-shot `gtPickMode`.
  - [x] `PinPopupDialog` displays full JPEG + `bbox_norm` + GCS-cropped ROI preview, observation history switcher, operator verify/note controls, VLM 4-field display slot, mandatory non-medical disclaimer, and `vlmAnalysisRequested` signal.
- **Verification:** Full MSVC build (`0` warnings) + `ctest --test-dir build --output-on-failure` (`104/104` passed; commit `74a8c90`, review APPROVED)

## Task 4: `SarPanel` (3-Tab Right Dock) [Scope: M]
- **Dependencies:** Task 1, Task 2, Task 3
- **Files:** `gcs_cpp/ui/sar_panel.{hpp,cpp}`, `gcs_cpp/tests/test_sar_ui.cpp`, `gcs_cpp/CMakeLists.txt`
- **Acceptance Criteria:**
  - [x] Tab 1 (`Tespitler`): status filter, hide false positives toggle, tabular pin list, open detail/focus signals.
  - [x] Tab 2 (`Pi 5 Sağlık & Kontrol`): `:14560` server start/stop/port, live `PI_HEALTH` cards, `PAUSE`/`RESUME`/`CAPTURE_NOW`, model/dedup/`geo_mode`, and 2-axis `CameraMount` (`pitch/roll/yaw` + `MountFrame`) `SET_CAMERA_MOUNT` sender.
  - [x] Tab 3 (`Deney & GT`): GT CRUD + map pick trigger, live Saha KPI summary (`ort ± ss` error, duplicate ratio, latency, FPS), CSV bundle export.
- **Verification:** Full MSVC build (`0` warnings) + `ctest --test-dir build --output-on-failure` (`106/106` passed; commit `fd07c7c`, review APPROVED)

## Task 5: `MainWindow` SAR Integration [Scope: M]
- **Dependencies:** Task 1, Task 2, Task 3, Task 4
- **Files:** `gcs_cpp/ui/main_window.{hpp,cpp}`, `gcs_cpp/tests/test_ui_widgets.cpp`
- **Acceptance Criteria:**
  - [x] `MainWindow` instantiates `SarDetectionStore`, `SarBridgeServer`, `DetectionPinOverlay`, `SarPanel` right dock (`layoutVersion = 3`), and non-fatal `:14560` busy-port handling.
  - [x] Clicking map pin opens/updates `PinPopupDialog`; GT map-pick updates `SarPanel` coordinates cleanly; `1280x720` layout & clean shutdown verified.
- **Verification:** Full MSVC build (`0` warnings) + `ctest --test-dir build --output-on-failure` (`108/108` passed + `SarGcs.exe --smoke-exit` exit `0`; commit `d26d87e`, review APPROVED)

## Task 6: `sim/mock_pi5_vision.py`, Live Loopback, Whole-Branch Review & Docs Sync [Scope: M]
- **Dependencies:** Task 5
- **Files:** `sim/mock_pi5_vision.py`, `PROJECT_CONTEXT.md`, `spec/capability-map.md`, `tasks/todo.md`
- **Acceptance Criteria:**
  - [x] Pure stdlib `sim/mock_pi5_vision.py` emits valid `QImage`-decodable JPEGs (`SAR1` TCP `:14560`), `TIME_SYNC_REQ`, `PI_HEALTH`, duplicate UUID & `< 5 m` clustered detections, and replies to `VISION_CMD`.
  - [x] Live loopback between `mock_pi5_vision.py` and `SarBridgeServer` / `SarDetectionStore` verified end-to-end.
  - [x] Whole-branch `code-reviewer` (`pro`) + clean `HEAD` `ctest` pass with zero warnings.
- **Verification:** Full CTest (`109/109` passed, `0` MSVC `/W4` warnings) + `LiveMockPi5VisionScriptEndToEnd` (`1936 ms`) + whole-branch `code-reviewer` (`APPROVED`, 0 Critical, 0 Important)
