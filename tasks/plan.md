# Implementation Plan: `gcs-sar-pins` (V1)

**Spec:** [SPEC-gcs-sar-pins.md](../spec/SPEC-gcs-sar-pins.md) (Status: `approved`)  
**Branch:** `feat/gcs-sar-pins` (branched from `main` after commit `docs(gcs-sar-pins): add approved V1 spec and 6-task TDD plan`)  
**Workflow:** Strict RED -> GREEN -> VERIFY -> COMMIT via `subagent-driven-development` (`Model: "pro"` Implementer + fresh `code-reviewer` per task).

---

## Global Build, Style & Verification Gate
- **Compiler & Environment**: Windows MSVC 2022 x64 (`/W4 /utf-8 /permissive-`, 0 warnings), C++20, Qt 6.8.3 (`Widgets`, `Network`, `Sql`, `Test`), Ninja.
- **Wrapper**:
  ```bat
  cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && set "PATH=C:\Qt\6.8.3\msvc2022_64\bin;%PATH%" && set "QT_QPA_PLATFORM=offscreen" && cmake --build build --target sar_protocol sar_protocol_tests SarGcs gcs_core_tests && ctest --test-dir build --output-on-failure'
  ```
- **Monochrome Academic Aesthetic**: Strictly reuse [ui/theme.hpp](../gcs_cpp/ui/theme.hpp) (`#0E0E0E` / `#161616` / `#2E2E2E` / `#F0F0F0` / `#8A8A8A` + `#C44545` SAR alert/warning accent only). No pastel/neon AI slop.
- **Key Review Focuses Across Whole Branch**:
  1. **Atomic Idempotency & Path Traversal Safety** (`SarDetectionStore`): `event_uuid` sanitized (`[^A-Za-z0-9_-]` rejected/stripped, zero path escape), transaction-guarded duplicate vs `IDEMPOTENCY_CONFLICT` detection, atomic `QSaveFile` JPEG persistence + cleanup if DB commit fails.
  2. **Restart-Safe `SpatialDeduplicator` Re-Seeding**: Opening an existing `sar_detections.sqlite` reloads prior `sar_targets` rows cleanly so `target_id`s never reset/collide after GCS restart.
  3. **Packet Integrity & Framing Resilience** (`SarBridgeServer`): Complete `SAR1` header/payload bounds via `sar::wire::FrameDecoder`, SHA-256 verification before ingestion, partial/coalesced TCP chunks, corrupt frame `ERROR_FRAME` + clean socket drop, stale peer replacement, `VISION_CMD` 5 s timeout cleanup.
  4. **Screen-Space Map Hit-Testing & Non-Blocking Geo Fallback**: `DetectionPinOverlay` hit-tests via `mapProjection.geoToScreen(...)` (`<= 18 px`), single-shot `gtPickMode` suppresses waypoint clicks without modifying `OfflineMapWidget`; `SarDetectionStore` falls back gracefully on `RayAboveHorizon`.
  5. **RFC-4180 + Formula-Injection-Safe CSV Export & Qt Teardown**: Reuse formula-prefix escaping (`=`, `+`, `-`, `@`, `\t`, `\r`), `QSaveFile` writes, unique `QSqlDatabase` connection names removed on `close()`, non-fatal `:14560` busy-port handling in `MainWindow`.

---

## Pre-Flight Interface Matrix

| Producer -> Consumer | Exact Contract |
|---|---|
| Task 1 (`sar_types.hpp`, `sar_detection_store.hpp`) -> Tasks 2–6 | `OperatorStatus`, `VlmStatus`, `SarTarget`, `SarDetectionRecord`, `GroundTruthPoint`, `SarExperimentMetrics`, `SarIngestionResult`, `SarDetectionStore` (`ingestDetection`, `updateOperatorStatus`, `updateTargetVlmResult`, `logPiHealth`, `addGroundTruth`, `removeGroundTruth`, `computeMetrics`, `exportExperimentCsvBundle`) |
| Task 2 (`sar_bridge_server.hpp`) -> Tasks 4, 5, 6 | `SarBridgeServer(SarDetectionStore*, QObject*)`, `start(host, port)`, `stop()`, `isListening()`, `serverPort()`, `hasClient()`, `sendVisionCommand(action, params_json)`, `setClockOffsetSyncEnabled(bool)`, `clientConnected`, `clientDisconnected`, `piHealthReceived`, `detectionIngested`, `visionCommandAcked`, `protocolError` |
| Task 3 (`detection_pin_overlay.hpp`, `pin_popup_dialog.hpp`) -> Tasks 4, 5 | `DetectionPinOverlay(SarDetectionStore*, QObject*)`, `setSelectedTargetId`, `setHideFalsePositives`, `setShowGroundTruthErrors`, `setGtPickMode`, `targetClicked`, `gtLocationPicked`, `overlayChanged`; `PinPopupDialog(QWidget*)`, `setTarget(...)`, `operatorStatusSubmitted`, `focusMapRequested`, `vlmAnalysisRequested` |
| Task 4 (`sar_panel.hpp`) -> Task 5 (`MainWindow`) | `SarPanel(SarDetectionStore*, SarBridgeServer*, QWidget*)`, `selectTarget(uint32_t)`, `setGtPickActive(bool)`, `setServerStatusText(const QString&, const char* role)`, `openTargetPopupRequested`, `focusTargetRequested`, `gtPickModeRequested`, `showFalsePositivesToggled`, `restartServerRequested(quint16)` |

---

## Ordered TDD Tasks

### Task 1: `SarDetectionStore` (`sar_types.hpp`, `sar_detection_store.{hpp,cpp}`) [Scope: L]
- **Files**: Create `gcs_cpp/core/sar/sar_types.hpp`, `gcs_cpp/core/sar/sar_detection_store.{hpp,cpp}`, `gcs_cpp/tests/test_sar_detection_store.cpp`; Modify `gcs_cpp/CMakeLists.txt`.
- **TDD Cases**:
  1. `AcceptsValidDetectionSavesJpegAtomicallyAndClustersWithin5Meters` (also tests re-opening existing SQLite DB file preserves `target_id`s & clusters new nearby points cleanly).
  2. `EnforcesAtomicIdempotencyForDuplicateAndConflictingPayloads` (`Accepted`, `DuplicateAck`, `Rejected + IDEMPOTENCY_CONFLICT`) and rejects traversal UUID (`../../evil`) safely.
  3. `ProjectsGcsCoordinatesOrFallsBackToVehicleGpsOnHorizonRay`.
  4. `TracksOperatorVlmUpdatesGroundTruthMetricsAndExportsRfc4180Csv`.
- **Verification**: Full build + `ctest` (0 `/W4` warnings).

### Task 2: `SarBridgeServer` (`sar_bridge_server.{hpp,cpp}`) [Scope: M]
- **Files**: Create `gcs_cpp/core/sar/sar_bridge_server.{hpp,cpp}`, `gcs_cpp/tests/test_sar_bridge_server.cpp`; Modify `gcs_cpp/CMakeLists.txt`.
- **TDD Cases**:
  1. `RespondsToTimeSyncAndLogsPiHealthAcrossFragmentedChunks` (also verifies SHA-256 verification and valid `DETECTION_EVENT` -> `DETECTION_ACK(ACCEPTED)` + duplicate ack over localhost TCP).
  2. `RejectsSha256MismatchAndMalformedSar1FramesSafely`.
  3. `SendsVisionCmdReceivesAckAndHandlesTimeoutAndReconnect`.
- **Verification**: Full build + `ctest` (0 `/W4` warnings).

### Task 3: `DetectionPinOverlay` & `PinPopupDialog` [Scope: L]
- **Files**: Create `gcs_cpp/ui/detection_pin_overlay.{hpp,cpp}`, `gcs_cpp/ui/pin_popup_dialog.{hpp,cpp}`, `gcs_cpp/tests/test_sar_ui.cpp`; Modify `gcs_cpp/CMakeLists.txt`.
- **TDD Cases**:
  1. `PinOverlayRendersStatesHitsNearestPinWithin18PxAndPicksGtOnce` (verifies `paint`, hit-test within 18 px, miss outside, `hide_false_positives`, and single-shot `gtPickMode` click emission).
  2. `PinPopupRendersBboxRoiCropMetadataOperatorVerifyAndVlmSlot` (verifies non-null JPEG + bbox + ROI crop pixmap rendering, operator verify signal, mandatory non-medical disclaimer text, and `vlmAnalysisRequested` signal).
- **Verification**: Full build + `ctest` (`QT_QPA_PLATFORM=offscreen`, 0 `/W4` warnings).

### Task 4: `SarPanel` (3-Tab Right Dock) [Scope: M]
- **Files**: Create `gcs_cpp/ui/sar_panel.{hpp,cpp}`; Expand `gcs_cpp/tests/test_sar_ui.cpp`; Modify `gcs_cpp/CMakeLists.txt`.
- **TDD Cases**:
  1. `SarPanelFiltersDetectionsUpdatesPiHealthAndEmitsCameraMountVisionCmd` (verifies 3 tabs, status filter + table refresh, live `PI_HEALTH` display, and 2-axis `SET_CAMERA_MOUNT` + `MountFrame` command dispatch to `SarBridgeServer` mock/client).
  2. `SarPanelManagesGroundTruthCalculatesKpiAndExportsCsv` (verifies GT add/remove, KPI label updates, and CSV directory export).
- **Verification**: Full build + `ctest` (0 `/W4` warnings).

### Task 5: `MainWindow` SAR Integration [Scope: M]
- **Files**: Modify `gcs_cpp/ui/main_window.{hpp,cpp}`, `gcs_cpp/tests/test_ui_widgets.cpp`.
- **TDD Cases**:
  - Update `MainWindowTest` + add `MainWindowSarIntegrationTest` verifying SAR dock registration, `DetectionPinOverlay` wiring on `OfflineMapWidget`, live `SarBridgeServer` `:0`/configured ingestion updating map overlay & table, GT map-pick roundtrip, graceful non-fatal busy-port warning when two `MainWindow` instances coexist, `layoutVersion = 3`, `1280x720` fit, and clean shutdown.
- **Verification**: Full build + `ctest` (0 `/W4` warnings).

### Task 6: `sim/mock_pi5_vision.py`, Live E2E Verification, Whole-Branch Review & Docs Sync [Scope: M]
- **Files**: Create `sim/mock_pi5_vision.py`, add optional automated Python + C++/headless QTest E2E loopback harness or verify via one-shot runner (`mock_pi5_vision.py` <-> `SarBridgeServer` live loopback); update `PROJECT_CONTEXT.md`, `spec/capability-map.md`, `tasks/todo.md`.
- **Verification**:
  - Whole-branch `code-reviewer` (`Model: "pro"`) over full `MERGE_BASE..HEAD` diff + at most 1 fix wave & scoped re-review.
  - Clean `HEAD` `ctest --test-dir build --output-on-failure` + live `mock_pi5_vision.py` loopback check (`TIME_SYNC`, `PI_HEALTH`, `DETECTION_EVENT` valid `QImage` JPEG + SHA-256 + `DUPLICATE_ACK` + `< 5 m` cluster + `VISION_CMD_ACK`).
  - Hand back to user with `finishing-a-development-branch` merge options for `feat/gcs-sar-pins`.
