# Spec: gcs-sar-pins — V1

- **Module ID**: `gcs-sar-pins`
- **Status**: `approved`
- **Depends on**: `sar-protocol` (`common/`), `gcs-core` (`gcs_cpp/core`, `gcs_cpp/ui`)
- **Consumers**: `gcs-vlm-engine` (Faz 3 VLM işçisi `PinPopupDialog` + `SarDetectionStore` + `SarPanel` kancalarını kullanır)
- **Capability Map**: [capability-map.md](./capability-map.md)

---

## Varsayımlar (Assumptions Surfaced)

1. **Tek Bağlantı Noktası, İki Kanal Ayrımı**: YKİ yalnızca tek bir Pi 5 bağlantı adresiyle konuşur; telemetri MAVLink UDP `:14550` akışından gelirken, SAR tespitleri, tek-kare JPEG görüntüleri, Pi 5 sağlık verisi (`PI_HEALTH`) ve vizyon kontrol komutları (`VISION_CMD`) `SarBridgeServer` (`QTcpServer`, varsayılan `:14560`) üzerinden akar.
2. **Adanmış SQLite WAL Veritabanı (`sar_detections.sqlite`)**: `SessionDatabase` uçuş sırasında 5 Hz telemetri yazımı yaparken SQLite yazma kilidi çekişmesi oluşmaması için SAR tespitleri, hedefler (`sar_targets`), Ground-Truth noktaları ve `PI_HEALTH` geçmişi ayrı bir `QSQLITE` WAL dosyasında (`<data_dir>/sessions/sar_detections.sqlite`) tutulur. JPEG dosyaları ise DB BLOB'u yerine `<data_dir>/captures/<sanitized_event_uuid>.jpg` yoluna atomik (`QSaveFile`) olarak yazılır.
3. **Coğrafi Konumlandırma Fallback Zinciri**: Pi 5 hafif ön-izdüşüm yaptıysa (`target_lat` & `target_lon` doluysa) doğrudan kullanılır (`geo_source = "pi5"`). Pi 5 boş bıraktıysa YKİ `sar::geo::bboxGroundPixel` + `sar::geo::projectPixelToGround` ile hesaplar (`geo_source = "gcs_projected"`). Uçak tutumu veya ufuk üstü ışın (`RayAboveHorizon` / `GroundRangeExceeded`) nedeniyle yer kesişimi başarısız olursa tespit asla atılmaz; son çare olarak İHA'nın kendi GPS konumu `(vehicle_lat, vehicle_lon)` kullanılır (`geo_source = "vehicle_fallback"`).
4. **Başlangıçta Kümeleme Belleği (`SpatialDeduplicator` Re-Seeding)**: YKİ kapatılıp açıldığında var olan `sar_detections.sqlite` veritabanı açılırken tüm `sar_targets` satırları yüklenir; böylece aynı sahada devam eden uçuşta yeni gelen tespitler önceki hedef ID'leriyle (`<= 5 m` yarıçap) eşleşmeye devam eder.
5. **Faz 3 (`gcs-vlm-engine`) İçin Hazır Yuvalar**: Bu modül Gemma 4 E4B `llama-server` sürecini başlatmaz; ancak her hedef için veritabanında `vlm_status` (`not_run` / `queued` / `running` / `completed` / `failed` / `unavailable`) + `vlm_json` sütunlarını, `SarDetectionStore::updateTargetVlmResult(...)` API'sini ve `PinPopupDialog` içinde 4 zorunlu alan + zorunlu tıbbi olmayan uyarı bandı + `vlmAnalysisRequested(QString event_uuid)` sinyalini eksiksiz sağlar.
6. **Monokrom Akademik Mühendislik Görünümü**: Tüm yeni UI bileşenleri (`DetectionPinOverlay`, `PinPopupDialog`, `SarPanel`) yalnızca [theme.hpp](../gcs_cpp/ui/theme.hpp) renk paletini ve QSS rollerini kullanır; kritik SAR pin vurgusu ve yanlış alarm uyarısı dışında renkli neon vurgu eklenmez.

---

## 1. Objective (Amaç ve Başarı İlişkisi)

Raspberry Pi 5'ten `SAR1` TCP (`:14560`) üzerinden gelen insan tespit olaylarını (**tek tam-kare JPEG + meta + SHA-256**), saat senkronizasyonu (`TIME_SYNC_REQ/RESP`) ve Pi 5 sağlık telemetrisini (`PI_HEALTH`) alan; tekrarlı iletimleri atomik `event_uuid` kilidiyle önleyen, 5 m Haversine kümelemeyle haritada tekil hedef pinleri oluşturan, operatör doğrulama & YKİ-tarafı ROI yakınlaştırma pop-up penceresi sunan, Pi 5'e `VISION_CMD` (2-eksen kamera montajı / gimbal `SET_CAMERA_MOUNT` dahil) gönderebilen ve SAR İHA saha deney metriklerini (`ortalama ± ss` konum hatası, tekrar oranı, gecikme, CSV dışa aktarım) hesaplayan alt sistemi **C++20 + Qt 6** üzerinde TDD ile inşa etmektir.

---

## 2. Tech Stack & Kısıtlar

- **Dil & Derleyici**: C++20, MSVC 2022 x64 (`/W4 /utf-8 /permissive-`, 0 uyarı), CMake `>= 3.24` + Ninja.
- **Qt 6.8.3 Modülleri**: Mevcut `gcs_core` hedeflerine bağlı `Qt6::Widgets`, `Qt6::Network` (`QTcpServer`/`QTcpSocket`), `Qt6::Sql` (`QSQLITE`), `Qt6::Core` (`QCryptographicHash`, `QSaveFile`, `QUuid`), `Qt6::Test`.
- **Harita & Veri**: Mevcut `sar::protocol` (`sar_protocol`), `IMapOverlay`, `MainWindow::addRightDockWidget(...)`, `ui/theme.hpp`.
- **Simülasyon**: `sim/mock_pi5_vision.py` (yalnız Python 3 standart kütüphane — harici paket yok).

---

## 3. Commands (Derleme & Test)

```bat
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && set "PATH=C:\Qt\6.8.3\msvc2022_64\bin;%PATH%" && set "QT_QPA_PLATFORM=offscreen" && cmake --build build --target sar_protocol sar_protocol_tests SarGcs gcs_core_tests && ctest --test-dir build --output-on-failure'
```

---

## 4. Dosya Yapısı

```text
gcs_cpp/
├── core/sar/
│   ├── sar_types.hpp               # OperatorStatus, VlmStatus, SarTarget, SarDetectionRecord, GroundTruthPoint, SarExperimentMetrics, SarIngestionResult
│   ├── sar_detection_store.hpp/.cpp# QSQLITE WAL DB + atomik UUID idempotency + 5m dedup + JPEG QSaveFile + GT & KPI CSV export
│   └── sar_bridge_server.hpp/.cpp  # QTcpServer :14560 + FrameDecoder/encodeFrame + SHA-256 + TIME_SYNC + VISION_CMD kuyruğu
├── ui/
│   ├── detection_pin_overlay.hpp/.cpp # OfflineMapWidget IMapOverlay pin & GT hata çizgisi katmanı (18 px tıklama)
│   ├── pin_popup_dialog.hpp/.cpp   # Tam kare + bbox_norm + kırpılmış ROI zoom, meta, gözlem geçişi, operatör doğrulama, VLM slotu
│   ├── sar_panel.hpp/.cpp          # 3 sekmeli sağ dock: Tespitler, Pi 5 Sağlık & Kontrol, Deney & GT
│   └── main_window.hpp/.cpp        # SarDetectionStore + SarBridgeServer + overlay + dock + GT harita seçim modu + layoutVersion=3
└── tests/
    ├── test_sar_detection_store.cpp
    ├── test_sar_bridge_server.cpp
    ├── test_sar_ui.cpp
    └── test_ui_widgets.cpp         # MainWindowTest SAR dock/overlay doğrulama güncellemesi
sim/
└── mock_pi5_vision.py              # Standalone stdlib SAR1 TCP :14560 Pi 5 simülatörü
```

---

## 5. Arayüz ve Veri Kontratı

### 5.1. Tipler (`gcs_cpp/core/sar/sar_types.hpp`, `namespace sar::gcs`)
- `enum class OperatorStatus { Pending = 0, Confirmed = 1, FalsePositive = 2 }` (SQLite metinleri: `"pending"`, `"confirmed"`, `"false_positive"`).
- `enum class VlmStatus { NotRun = 0, Queued, Running, Completed, Failed, Unavailable }` (SQLite metinleri: `"not_run"`, `"queued"`, `"running"`, `"completed"`, `"failed"`, `"unavailable"`).
- `struct SarTarget`:
  - `std::uint32_t target_id{0}`
  - `double lat_deg{0.0}`, `double lon_deg{0.0}`, `double best_confidence{0.0}`
  - `int observation_count{0}`
  - `OperatorStatus operator_status{OperatorStatus::Pending}`, `QString operator_note`
  - `QString best_event_uuid`
  - `VlmStatus vlm_status{VlmStatus::NotRun}`, `sar::msg::VlmAssessment vlm_assessment{}`, `bool has_vlm_assessment{false}`
  - `qint64 created_ms{0}`, `qint64 updated_ms{0}`
- `struct SarDetectionRecord`:
  - `QString event_uuid`
  - `std::uint32_t target_id{0}`, `qint64 session_id{0}`, `std::uint32_t track_id{0}`
  - `qint64 ts_capture_ms{0}`, `qint64 ts_send_ms{0}`, `qint64 gcs_rx_ms{0}`, `qint64 latency_ms{0}`
  - `double vehicle_lat{0.0}`, `double vehicle_lon{0.0}`, `double rel_alt_m{0.0}`, `double yaw_deg{0.0}`, `double roll_deg{0.0}`, `double pitch_deg{0.0}`
  - `double target_lat{0.0}`, `double target_lon{0.0}`, `QString geo_source` (`"pi5"`, `"gcs_projected"`, `"vehicle_fallback"`)
  - `sar::geo::CameraMount camera_mount{}`, `double confidence{0.0}`, `sar::geo::NormalizedBbox bbox_norm{}`, `sar::geo::ProjectionMode geo_mode{sar::geo::ProjectionMode::AttitudeCompensated}`
  - `QString model_name`, `QString payload_sha256`, `QString image_path`, `bool is_duplicate_cluster{false}`
- `struct GroundTruthPoint`: `qint64 gt_id{0}`, `QString label`, `double lat_deg{0.0}`, `double lon_deg{0.0}`, `QString notes`, `qint64 created_ms{0}`
- `struct SarExperimentMetrics`:
  - `int total_detections{0}`, `int total_targets{0}`, `int confirmed_targets{0}`, `int false_positive_targets{0}`, `int pending_targets{0}`
  - `int duplicate_clusters{0}`, `double duplicate_pin_ratio_pct{0.0}`
  - `double mean_latency_ms{0.0}`, `double max_latency_ms{0.0}`, `double mean_pi_fps{0.0}`
  - `int gt_matched_count{0}`, `double mean_pos_error_m{0.0}`, `double stddev_pos_error_m{0.0}`, `double max_pos_error_m{0.0}`
- `struct SarIngestionResult`:
  - `sar::msg::DetectionAck ack`
  - `bool target_created{false}`, `bool target_updated{false}`
  - `std::uint32_t target_id{0}`, `QString saved_image_path`

### 5.2. `SarDetectionStore` (`gcs_cpp/core/sar/sar_detection_store.hpp`)
- Yapıcı: `SarDetectionStore(QString db_path = "data/sessions/sar_detections.sqlite", QString captures_dir = "data/captures", QObject* parent = nullptr)`
- Yaşam döngüsü: `open()`, `close()`, `isOpen() const noexcept` (`:memory:` DB yolunu ve geçici test klasörlerini destekler; benzersiz `conn_name_` üretir).
- Çift-yapılandırma:
  - `setDeduplicationRadiusMeters(double radius_m)` (varsayılan `5.0`, `SpatialDeduplicator` üzerinden doğrulanır; yeni hedefler `sar_targets` satırındaki `MAX(target_id) + 1`'den devam eder).
  - `setClockOffsetMs(std::optional<std::int64_t> offset_ms)`: biliniyorsa `latency_ms = gcs_rx_ms - (ts_capture_ms + *offset_ms)` hesaplanır (min `0` kıstırmalı değil — ham değer veya `>= 0` ölçümlü; negatif saat kayması halinde `std::max<qint64>(0, ...)` güvenli; ofset yoksa `gcs_rx_ms - ts_capture_ms` kullanılır).
- Alım ve Sorgular:
  - `SarIngestionResult ingestDetection(const sar::msg::DetectionEvent& event, const QByteArray& jpeg_bytes, qint64 gcs_rx_ms, qint64 session_id = 0)`
    - UUID temizleme: `[^A-Za-z0-9_-]` karakterlerini temizle (`..`, `/`, `\` engellenir); boşsa reddet.
    - SQL `TRANSACTION` içinde önce `SELECT target_id, payload_sha256, vehicle_lat, vehicle_lon, ts_capture_ms FROM sar_detections WHERE event_uuid = ?` ile atomik tekillik kontrolü yapar (`event_uuid PRIMARY KEY`):
      - Eşleşen satır varsa ve (`payload_sha256 == incoming_sha` veya ikisi de boşken `(vehicle_lat, vehicle_lon, ts_capture_ms)` eşleşiyorsa) → `DetectionAckStatus::DuplicateAck` döner, JPEG'i yeniden yazmaz, yeni tespit/hedef eklemez.
      - Aynı `event_uuid` fakat farklı `payload_sha256` (veya farklı içerik) varsa → `DetectionAckStatus::Rejected`, `error_code = "IDEMPOTENCY_CONFLICT"`.
    - Yeni tespit ise JPEG boş değilse `<captures_dir>/<sanitized_uuid>.jpg` yoluna `QSaveFile` ile yazar; coğrafi koordinatı belirler (`pi5` -> `gcs_projected` -> `vehicle_fallback`); `SpatialDeduplicator` ile `target_id` atar; yeni `sar_targets` ekler veya yüksek güvende (`confidence > best_confidence`) koordinat/`best_event_uuid`'yi güncelleyip `observation_count` artırır; sinyaller yayar: `targetAdded`, `targetUpdated`, `detectionAdded`.
  - `bool updateOperatorStatus(std::uint32_t target_id, OperatorStatus status, const QString& note)` -> `targetUpdated` yayar.
  - `bool updateTargetVlmResult(std::uint32_t target_id, VlmStatus status, const std::optional<sar::msg::VlmAssessment>& assessment = std::nullopt)` -> Faz 3 VLM kancası; `sar_targets.vlm_status` & `vlm_json` günceller ve `targetUpdated` yayar.
  - `void logPiHealth(const sar::msg::PiHealth& health, qint64 gcs_rx_ms)` -> `sar_pi_health` tablosuna yazar ve `piHealthLogged` yayar.
  - `QList<SarTarget> targets() const`, `std::optional<SarTarget> targetById(std::uint32_t target_id) const`, `QList<SarDetectionRecord> detectionsForTarget(std::uint32_t target_id) const`, `std::optional<SarDetectionRecord> detectionByUuid(const QString& event_uuid) const`, `QList<SarDetectionRecord> allDetections() const`, `std::optional<sar::msg::PiHealth> latestPiHealth() const`.
  - Ground-Truth CRUD: `qint64 addGroundTruth(const QString& label, double lat_deg, double lon_deg, const QString& notes = {})`, `bool removeGroundTruth(qint64 gt_id)`, `QList<GroundTruthPoint> groundTruthPoints() const`, `double dedupRadiusMeters() const noexcept` (`targetsChanged` / `groundTruthChanged` sinyalleri).
  - Deney KPI & CSV:
    - `SarExperimentMetrics computeMetrics() const`: Her `OperatorStatus != FalsePositive` hedef (veya `FalsePositive` hariç yoksa tüm hedefler değil — yalnız `Pending` + `Confirmed` hedefler!) ile en yakın `GroundTruthPoint` arasında `sar::geo::haversineDistanceMeters` ölçülerek `gt_matched_count`, `mean_pos_error_m`, `stddev_pos_error_m` (`N > 0` örnek standart sapma / `N == 1` iken `0.0`), `max_pos_error_m`, `duplicate_pin_ratio_pct = 100.0 * duplicate_clusters / total_detections`, `mean_latency_ms`, `mean_pi_fps` hesaplanır.
    - `bool exportExperimentCsvBundle(const QString& output_dir, QString* error_out = nullptr) const`: RFC-4180 güvenli (SessionDatabase kaçış mantığıyla aynı `=`/`+`/`-`/`@` CSV formül enjeksiyon korumalı) 4 dosya yazar: `sar_detections.csv`, `sar_gt_errors.csv`, `sar_pi_health.csv`, `sar_kpi_summary.csv`.

### 5.3. `SarBridgeServer` (`gcs_cpp/core/sar/sar_bridge_server.hpp`)
- Bağlantı: `start(const QHostAddress& bind_addr = QHostAddress::AnyIPv4, quint16 port = 14560)`, `stop()`, `isListening() const noexcept`, `serverPort() const noexcept`, `hasClient() const noexcept`, `QString peerAddressString() const`.
- Saat Ofseti: İçerisinde `sar::time::ClockSyncEstimator clock_sync_` taşır; `TIME_SYNC_REQ` (`seq`, `t1_client_tx_ms`) alınca anında `t2_server_rx_ms` ve `t3_server_tx_ms` (`QDateTime::currentMSecsSinceEpoch()`) doldurup `TIME_SYNC_RESP` döndürür; ek olarak istemci varsa kendi estimator'ında `t1,t2,t3,t4` örneği kaydedilmesi için `std::optional<qint64> estimatedClockOffsetMs() const` sağlar veya Pi 5 saat farkını izleyip store'a aktarır (`store_->setClockOffsetMs(...)` — not: Pi 5 kendi saatini senkronladığında veya tek yönlü fark varsa `qint64` epoch farkı `t2 - t1` kabaca bilinse de RFC/NTP gibi tam RTT için iki yönlü ölçüm gerekir; `t2 - (t1 + half_rtt)` yalnızca Pi 5 geri bildirim yoksa kaba sınır taşır, `ClockSyncEstimator` tam 4 zaman damgası kullanır).
- Alınan `DETECTION_EVENT`:
  1. `header.payload.size()` doğrulaması `sar::msg::deserializeDetectionEvent` içinde yapılır (`PayloadSizeMismatch` kontrolü).
  2. `event.payload_sha256` boş değilse `QCryptographicHash::hash(..., QCryptographicHash::Sha256).toHex()` karşılaştırılır; uyuşmuyorsa `DETECTION_ACK(status = Rejected, error_code = "PAYLOAD_SHA256_MISMATCH")` dönülür ve diske/DB'ye yazılmaz!
  3. `SarDetectionStore::ingestDetection(...)` çağrılır (`session_id_provider_` varsa güncel `SessionDatabase::activeSessionId()` alınır); dönen `DetectionAck` JSON'u `encodeFrame(MessageType::DetectionAck, ...)` ile Pi 5'e geri yazılır.
  4. Çerçeve başlığı/JSON/checksum hatasında `ERROR_FRAME` cevabı dönülür ve bozuk çerçeve durumunda soket kapatılır.
- Gönderilen `VISION_CMD`:
  - `QString sendVisionCommand(sar::msg::VisionCmdAction action, const QString& params_json = QStringLiteral("{}"))`: UUID `cmd_id` üretir, `encodeFrame(MessageType::VisionCmd, ...)` ile bağlı istemciye gönderir, bekleyen komut zamanlayıcısını (`5000 ms`) başlatır, `VISION_CMD_ACK` gelince eşleşen `cmd_id` için `visionCommandAcked(QString cmd_id, bool accepted, QString message)` yayar; zaman aşımında `accepted = false, message = "Zaman aşımı (5 sn)"` yayar. Bağlı istemci yoksa hemen boş string veya `visionCommandFailed` döndürür.

### 5.4. UI Bileşenleri (`DetectionPinOverlay`, `PinPopupDialog`, `SarPanel`, `MainWindow`)
- **`DetectionPinOverlay`** (`gcs_cpp/ui/detection_pin_overlay.hpp`):
  - `IMapOverlay` gerçekler; `SarDetectionStore*` gözlemler (target ekleme/güncelleme/GT değişimi -> `overlayChanged()` veya bağlı `OfflineMapWidget::update()` tetikler).
  - Görünüm: Seçili pin halkası, durum bazlı çizim (`Pending`: `#C44545` vurgu halkalı siyah rozet; `Confirmed`: `#F0F0F0` katı beyaz dolgu, koyu yazı `#0E0E0E`; `FalsePositive`: soluk kesikli `#666666` gri çerçeve — filtreyle gizlenebilir), opsiyonel GT noktaları (`+` beyaz çapraz işaret) ve her onaylı/bekleyen hedef ile en yakın GT arası kesikli hata çizgisi (`X.X m`).
  - `handleClick`: `gt_pick_mode_` etkinse tıklanan `geo_pos`'u `gtLocationPicked(lat, lon)` sinyaliyle yayıp tek atımda `setGtPickMode(false)` yapar (`true` döner). Aksi halde ekranda piksellere dönüştürülmüş pinlere `<= 18.0 px` Öklid mesafesi içindeki en yakın hedefi seçer ve `targetClicked(target_id)` yayar (`true` döner).
- **`PinPopupDialog`** (`gcs_cpp/ui/pin_popup_dialog.hpp`):
  - `setTarget(const SarTarget&, const QList<SarDetectionRecord>& detections)`:
    - Tam-kare `QPixmap` üzerinde `bbox_norm` çerçevesi (`#C44545` vurgu + güven skoru etiketi);
    - Aynı görüntüden YKİ tarafında kırpılmış (`%35` bağlam marjlı) **ROI Yakınlaştırma** önizlemesi;
    - Koordinat (`lat, lon`) + `"Kopyala"` düğmesi, `geo_source`, `track_id`, gecikme (`ms`), model adı, İHA tutumu ve `CameraMount` açıları (`pitch/roll/yaw`, `MountFrame`);
    - Kümelemedeki çoklu tespitler arası geçiş (`QComboBox` / liste);
    - Operatör Doğrulama düğmeleri (`Onayla`, `Yanlış Alarm`, `Beklemede`) + not alanı -> `operatorStatusSubmitted(target_id, status, note)` sinyali;
    - `"Haritada Odakla"` düğmesi -> `focusMapRequested(lat, lon)` sinyali;
    - **Karar Destek VLM Bölümü (Faz 3 Yuvası)**: `vlm_status` rozeti, `pozisyon` / `hareket_ipucu` / `gorunur_yaralanma` / `cevre_enkaz` / `ozet` salt okunur kutuları, sabit alt uyarı: *"Otomatik durum betimlemesi (tıbbi tanı değildir — nihai karar sahadaki ekibindir)."* ve `"VLM Analizi İste (Gemma 4)"` düğmesi (`vlmAnalysisRequested(best_event_uuid)` sinyali).
- **`SarPanel`** (`gcs_cpp/ui/sar_panel.hpp`):
  - 3 sekmeli sağ dock paneli (`sarTabs`):
    1. **Sekme 1 — `Tespitler`**: Filtre (`Tümü` / `Bekleyen` / `Onaylı` / `Yanlış Alarm`) + yanlış alarm haritada gizle kutusu, tablo (`#ID`, `Durum`, `Güven`, `Gecikme`, `Gözlem`, `VLM`, `Koordinat`), çift tıklama veya `"Detay / Pop-up Aç"` -> `openTargetPopupRequested(target_id)`.
    2. **Sekme 2 — `Pi 5 Sağlık & Kontrol`**: `:14560` port ayarı + Başlat/Durdur + bağlı istemci/ofset durumu, canlı `PI_HEALTH` kartları (FPS, CPU Sıcaklık, CPU/RAM %, Kuyrukta Bekleyen, Wi-Fi RSSI, Kamera/MAVLink durumu), Uzaktan Komutlar (`PAUSE`/`RESUME`/`CAPTURE_NOW`, Model seçimi, Dedup Yarıçapı `m`, `geo_mode`), ve **2-Eksen Kamera Montajı / Gimbal (`SET_CAMERA_MOUNT`: `pitch_deg [-90..90]`, `roll_deg [-90..90]`, `yaw_deg [-180..360]`, `MountFrame`)**.
    3. **Sekme 3 — `Deney & GT`**: Ground-Truth ekleme formu (`Etiket`, `Lat`, `Lon`, `"Haritadan Seç"`, `"GT Ekle"`, `"Seçili GT Sil"`), GT listesi, Canlı KPI tablosu (Toplam Tespit / Tekil Pin / Tekrar Oranı `%` / Ort. Gecikme `ms` / Ort. FPS / Konum Hatası `ort ± ss (m)`), ve `"SAR Deney CSV Dışa Aktar..."` düğmesi.
- **`MainWindow`** (`gcs_cpp/ui/main_window.{hpp,cpp}`):
  - `data_dir` altında `sessions/sar_detections.sqlite` ve `captures/` açar; `SarBridgeServer`'ı başlangıçta `:14560` üzerinde başlatmayı dener (port meşgulse uygulama çökmez, durum çubuğu & `SarPanel` meşgul bilgisini gösterir).
  - `DetectionPinOverlay`'i `map_widget_->addOverlay(...)` ile bağlar, `SarPanel`'i `addRightDockWidget(QStringLiteral("SAR Tespit & Pi 5"), sar_panel_)` ile sağ rıhtıma ekler; pencere düzeni sürümünü `window/layoutVersion = 3` yapar.
  - `MainWindow::sarDetectionStore()`, `sarBridgeServer()`, `sarPanel()`, `detectionOverlay()` erişimlerini test ve Faz 3 (`gcs-vlm-engine`) için açık bırakır.

### 5.5. Simülatör (`sim/mock_pi5_vision.py`)
- Bağımsız Python 3 standart kütüphane (`argparse`, `hashlib`, `json`, `socket`, `struct`, `time`, `uuid`, `zlib`).
- Kendi içinde geçerli (Qt `QImage::fromData` ile çözülebilen) gömülü minimal JPEG baytları barındırır; her tespit olayında JPEG `SOI` sonrasına benzersiz `COM` (`0xFF 0xFE`) yorum bloğu ekleyerek **gerçekçi, geçerli ve olaya özgü SHA-256 üreten JPEG** üretir (harici dosya/Pillow gereksinimi sıfır!).
- Çerçeveli TCP `:14560` akışı: `TIME_SYNC_REQ`, `PI_HEALTH` (1 Hz), `DETECTION_EVENT` senaryosu (yeni hedef, aynı UUID tekrar iletim testi `--send-duplicate`, `< 5 m` ikinci küme tespit), `VISION_CMD` alımı + `VISION_CMD_ACK` yanıtı (`SET_CAMERA_MOUNT`, `CAPTURE_NOW` vb.).
