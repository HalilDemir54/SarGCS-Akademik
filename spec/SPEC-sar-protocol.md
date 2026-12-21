# Spec: sar-protocol — V1

- **Module ID**: `sar-protocol`
- **Status**: `approved`
- **Consumers**: `gcs-core`, `gcs-sar-pins`, `gcs-vlm-engine`, `pi5-vision-sync`
- **Capability Map**: [capability-map.md](./capability-map.md)

---

## Varsayımlar (Assumptions Surfaced)

1. **Ağ Portları**: MAVLink UDP YKİ portu `:14550`, Pi 5 yerel MAVLink UDP portu `127.0.0.1:14540`, SAR Olay/Kontrol TCP portu `:14560` olacaktır.
2. **Qt Bağımsız Çekirdek**: `common/` altındaki `sar_protocol` kütüphanesi **sıfır Qt ve sıfır OpenCV bağımlılığı** ile saf C++20 statik kütüphane olarak yazılacaktır; böylece aynı kaynak kod hem Windows YKİ'de (MSVC x64) hem de headless Raspberry Pi 5 Linux'ta (GCC) birebir derlenebilir.
3. **2-Eksen Ayarlanabilir Kamera Montajı & Gimbal Hazırlığı**: Kamera montajı **2 aktif eksende (`pitch_deg`, `roll_deg`)** ve **`yaw_deg` ofsetiyle** ayarlanabilir olacak; ayrıca açık `MountFrame` (`BodyFixed`, `EarthStabilized`, `EarthYawStabilized`) alanı sayesinde hem şimdiki burun altı sabit eğik montaj (`15°` açılı) hem de ileride eklenecek 2-eksen / 3-eksen stabilize gimbal protokol değişmeden desteklenecektir.
4. **Pi 5 Yük Azaltma — Tek Tam-Kare JPEG + YKİ İşleme**: Pi 5 üzerindeki işlem yükünü en aza indirmek için her `DETECTION_EVENT` çerçevesi **yalnızca TEK tam-kare JPEG** (`jpeg_size == payload_len`) taşır; Pi 5 tarafında kırpma veya ikinci JPEG kodlama yapılmaz. YKİ ham pozu (`vehicle_lat/lon`, `rel_alt_m`, `roll/pitch/yaw`), `camera_mount`, `bbox_norm` ve tek JPEG'i alır; yerel ROI kırpmayı (Gemma 4 E4B için) ve istenirse koordinat yeniden izdüşüm/iyileştirmesini kendi tarafında yapar.
5. **Saha Ağ Güvenliği**: V1 yerel kapalı Wi-Fi sahasında çalıştığı için TCP `:14560` düz TCP + çerçeve doğrulama (magic/version/boyut sınırı + SHA-256 bütünlük alanı) kullanır; TLS şifrelemesi V2'ye ertelenmiştir.

---

## 1. Objective (Amaç ve Başarı İlişkisi)

Bu modül; **Raspberry Pi 5 yardımcı bilgisayarı** ile **C++ / Qt 6 Yer Kontrol İstasyonu (YKİ)** arasındaki veri sözleşmesini, tel üzerindeki ikili çerçevelemeyi (framing), idempotent Store-and-Forward onay mekanizmasını, RTT saat senkronizasyonunu ve 2-eksen montaj/gimbal uyumlu Piksel → WGS84 konumlandırma ile 5 m tekrar eleme matematiğini tek bir ortak kontratta tanımlar.

Doğrudan hizmet ettiği **Saha KPI Hedefleri**:
- **Pi 5 Uçuşta ≥ 15 FPS**: Pi 5 yalnızca hafif tespit + tek JPEG aktarımı yapar; ROI kırpma ve yeniden izdüşüm YKİ'ye taşınır.
- **Konumlandırma Hatası ≤ 10 m**: İHA pozu + 2-eksen kamera montajı/gimbal açısından deterministik 3B yer izdüşümü (`GroundRangeExceeded` ve `RayAboveHorizon` korumalı).
- **Tekrar Eden Pin ≤ %10**: Yapılandırılabilir yarıçaplı (`5.0 m` varsayılan) Haversine tabanlı uzamsal kümeleme.
- **Tespitten Pine Gecikme ≤ 5 sn**: İnternetsiz sahada Pi 5 ↔ YKİ saat farkını telafi eden RTT saat ofseti tahmini.
- **Bağlantı Kopmasında Sıfır Kayıp**: Pi 5 SQLite kuyruğu ve YKİ atomik `event_uuid` kilidi ile `at-least-once` iletim + `exactly-once` pin oluşturma.

---

## 2. Tech Stack

- **Dil**: C++20 (`std::optional`, `std::span`, `std::string_view`, `<cstdint>`, `<cmath>`, `<chrono>`)
- **Derleyiciler**:
  - Windows: MSVC 2022 x64 (`Visual Studio 2022 BuildTools`, `/W4`)
  - Raspberry Pi 5 (64-bit OS): GCC 12+ (`-Wall -Wextra -Wpedantic`)
- **Derleme Sistemi**: CMake `>= 3.24` + Ninja
- **Bağımlılıklar (`CMake FetchContent`, sabit etiketli)**:
  - `nlohmann/json` (`v3.11.3`) — JSON başlık serileştirme/ayrıştırma
  - `googletest` (`v1.15.2`) — Yalnızca test hedefi için (`SAR_BUILD_TESTS=ON`)
- **Python Tel Uyumluluğu**: İkili başlık big-endian (ağ bayt sırası) olduğu için Pi 5 Python servisi standart `struct.pack("!4sHHII", ...)` + `json.dumps(...)` ile ek C++ binding gerektirmeden konuşur.

---

## 3. Commands (Derleme ve Test Komutları)

### Windows (MSVC 2022 x64 + Ninja)
```powershell
# 1. 64-bit MSVC ortamını yükle (Qt 6 msvc2022_64 ile eşleşmesi için zorunlu)
& "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64 -HostArch amd64

# 2. Yapılandır
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DSAR_BUILD_TESTS=ON

# 3. Derle
cmake --build build --target sar_protocol sar_protocol_tests

# 4. Birim testlerini çalıştır
ctest --test-dir build --output-on-failure
```

### Linux / Raspberry Pi 5 (64-bit)
```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DSAR_BUILD_TESTS=ON
cmake --build build --target sar_protocol sar_protocol_tests
ctest --test-dir build --output-on-failure
```

---

## 4. Project Structure

```text
<REPO_ROOT>\
├── CMakeLists.txt                                  # Kök CMake (common/ her platformda derlenir, gcs_cpp/ opsiyonel)
├── CMakePresets.json                               # windows-x64-debug, windows-x64-release, linux-pi5 önayarları
└── common/
    ├── CMakeLists.txt
    ├── include/sar_protocol/
    │   ├── error.hpp                               # ErrorCode, ProtocolError, Result<T>
    │   ├── types.hpp                               # GeoPoint, PixelPoint, CameraIntrinsics, CameraMount, MountFrame, VehiclePose, NormalizedBbox, VlmAssessment, mesaj struct'ları
    │   ├── geo.hpp                                 # haversineDistanceMeters, offsetMetersToGeo, projectPixelToGround, SpatialDeduplicator
    │   ├── clock_sync.hpp                          # ClockSyncSample, ClockSyncEstimator
    │   ├── framing.hpp                             # FrameHeader, MessageType, RawFrame, encodeFrame, FrameDecoder
    │   └── messages.hpp                            # Tüm mesajlar için JSON encode/decode + sınır doğrulama
    ├── src/
    │   ├── geo.cpp
    │   ├── clock_sync.cpp
    │   ├── framing.cpp
    │   └── messages.cpp
    └── tests/
        ├── test_types_smoke.cpp
        ├── test_geo.cpp
        ├── test_dedup.cpp
        ├── test_framing.cpp
        ├── test_messages.cpp
        └── test_clock_sync.cpp
```

---

## 5. Arayüz ve Tel Protokolü Sözleşmesi (Contract)

### 5.1. Ortak Hata Semantiği (`error.hpp`)

Her ayrıştırma, doğrulama ve coğrafi hesaplama API'si istisna fırlatmak veya tutarsız `null/bool` döndürmek yerine tek tip **`sar::Result<T>`** döndürür:

```cpp
enum class ErrorCode : std::uint16_t {
    Ok = 0,
    InvalidMagic,
    UnsupportedVersion,
    UnknownMessageType,
    HeaderTooLarge,
    PayloadTooLarge,
    InvalidJson,
    MissingRequiredField,
    InvalidFieldValue,
    PayloadSizeMismatch,
    IdempotencyConflict,
    InvalidCoordinate,
    InvalidAltitude,
    RayAboveHorizon,
    InvalidCameraIntrinsics,
    InvalidCameraMount,
    GroundRangeExceeded,
};

struct ProtocolError {
    ErrorCode code{ErrorCode::Ok};
    std::string message;
};

template <typename T>
struct Result {
    std::optional<T> value;
    ProtocolError error;
    [[nodiscard]] bool ok() const noexcept { return value.has_value(); }
    [[nodiscard]] explicit operator bool() const noexcept { return ok(); }
};
```

> **Kural**: Hiçbir `sar::` public fonksiyonu dışarıya yakalanmamış C++ istisnası (`nlohmann::json::exception` dahil) sızdırmaz; tüm dış girdi hataları sınırda yakalanıp `ProtocolError` ile döner.

---

### 5.2. İkili Çerçeve Başlığı (TCP `:14560`, 16 Bayt, Big-Endian)

Her TCP mesajı aşağıdaki **16 baytlık sabit başlık** ile başlar; ardından `header_len` baytlık UTF-8 JSON ve varsa `payload_len` baytlık ikili veri (JPEG) gelir:

| Ofset | Boyut | Tip (Network Byte Order) | Alan | Değer / Kısıt |
|---|---|---|---|---|
| `0` | 4 bayt | `char[4]` | `magic` | `"SAR1"` (`0x53, 0x41, 0x52, 0x31`) |
| `4` | 2 bayt | `uint16_be` | `version` | `1` |
| `6` | 2 bayt | `uint16_be` | `msg_type` | `MessageType` enum değerleri |
| `8` | 4 bayt | `uint32_be` | `header_len` | `1 <= header_len <= 65536` (64 KiB üst sınır) |
| `12` | 4 bayt | `uint32_be` | `payload_len` | `0 <= payload_len <= 4194304` (4 MiB üst sınır) |

Python karşılığı: `struct.pack("!4sHHII", b"SAR1", 1, msg_type, len(header_bytes), len(payload_bytes))`

**Mesaj Tipleri (`MessageType : uint16_t`)**:

| Kod | İsim | Yön | Payload Kullanımı |
|---|---|---|---|
| `0x0001` | `TIME_SYNC_REQ` | Pi 5 → YKİ | `payload_len = 0` |
| `0x0002` | `TIME_SYNC_RESP` | YKİ → Pi 5 | `payload_len = 0` |
| `0x0010` | `DETECTION_EVENT` | Pi 5 → YKİ | Tek tam-kare JPEG (`jpeg_size == payload_len`) |
| `0x0011` | `DETECTION_ACK` | YKİ → Pi 5 | `payload_len = 0` |
| `0x0020` | `PI_HEALTH` | Pi 5 → YKİ | `payload_len = 0` |
| `0x0030` | `VISION_CMD` | YKİ → Pi 5 | `payload_len = 0` |
| `0x0031` | `VISION_CMD_ACK` | Pi 5 → YKİ | `payload_len = 0` |
| `0x00FF` | `ERROR_FRAME` | Çift Yönlü | `payload_len = 0` |

**`FrameDecoder` Davranışı**:
- Akıştan parçalı gelen baytları (`feed(std::span<const std::uint8_t>)`) dahili tamponda biriktirir.
- İlk 4 bayt `"SAR1"` değilse hemen `ErrorCode::InvalidMagic`, `version != 1` ise `ErrorCode::UnsupportedVersion`, `header_len == 0 || header_len > 65536` ise `ErrorCode::HeaderTooLarge`, `payload_len > 4194304` ise **bellek ayırmadan önce** `ErrorCode::PayloadTooLarge` döndürür.
- Tek bir `feed(...)` çağrısında 1'den fazla tam çerçeve varsa sırayla hepsini üretir; hata sonrası `reset()` tamponu temizleyip temiz durumdan devam etmeyi sağlar.

---

### 5.3. Mesaj JSON Şemaları ve Sınır Doğrulamaları

> **Geriye ve İleriye Uyumluluk Kuralı**: Ayrıştırıcılar bilinmeyen JSON alanlarını sessizce yoksayar (ileri uyumluluk); yeni alanlar yalnızca opsiyonel olarak eklenir, mevcut zorunlu alanların adı veya tipi değiştirilmez.

1. **`TIME_SYNC_REQ` (`0x0001`)**:
   ```json
   { "seq": 42, "t1_client_tx_ms": 1732030000100 }
   ```
   - `seq >= 0` (`uint64`), `t1_client_tx_ms > 0` (`int64`).

2. **`TIME_SYNC_RESP` (`0x0002`)**:
   ```json
   { "seq": 42, "t1_client_tx_ms": 1732030000100, "t2_server_rx_ms": 1732030002410, "t3_server_tx_ms": 1732030002411 }
   ```
   - `t3_server_tx_ms >= t2_server_rx_ms` zorunlu.

3. **`DETECTION_EVENT` (`0x0010`)**:
   ```json
   {
     "event_uuid": "550e8400-e29b-41d4-a716-446655440000",
     "track_id": 7,
     "ts_capture_ms": 1732030010000,
     "ts_send_ms": 1732030010120,
     "vehicle_lat": 40.912345,
     "vehicle_lon": 29.184321,
     "rel_alt_m": 25.4,
     "yaw_deg": 135.0,
     "roll_deg": 1.2,
     "pitch_deg": -2.5,
     "target_lat": 40.912398,
     "target_lon": 29.184375,
     "camera_mount": {
       "pitch_deg": -75.0,
       "roll_deg": 0.0,
       "yaw_deg": 0.0,
       "frame": "body_fixed"
     },
     "confidence": 0.87,
     "bbox_norm": [0.42, 0.35, 0.08, 0.16],
     "geo_mode": "attitude_compensated",
     "model_name": "yolo11n",
     "jpeg_size": 142300,
     "payload_sha256": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
   }
   ```
   - **Doğrulama Sınırları**:
     - `event_uuid`: boş olamaz.
     - `vehicle_lat ∈ [-90.0, 90.0]`, `vehicle_lon ∈ [-180.0, 180.0]` (`NaN`/`Inf` reddedilir → `InvalidCoordinate`).
     - `target_lat`, `target_lon` opsiyoneldir (`std::optional<double>` — Pi 5 hafif ön-izdüşüm yaptıysa doldurur, yoksa YKİ kendisi hesaplar; ikisi de ya birlikte geçerli aralıkta olmalı ya da ikisi birden boş/null bırakılmalıdır).
     - `rel_alt_m > 0.0` ve sonlu (`InvalidAltitude`).
     - `yaw_deg ∈ [-180.0, 360.0]` (dahili olarak `[0, 360)`'a normalize edilir), `roll_deg ∈ [-90.0, 90.0]`, `pitch_deg ∈ [-90.0, 90.0]`.
     - `camera_mount`: zorunlu nesne; `pitch_deg ∈ [-90.0, 90.0]`, `roll_deg ∈ [-90.0, 90.0]`, `yaw_deg ∈ [-180.0, 360.0]`, `frame ∈ {"body_fixed", "earth_stabilized", "earth_yaw_stabilized"}` (`InvalidCameraMount` / `InvalidFieldValue`).
     - `confidence ∈ [0.0, 1.0]`.
     - `bbox_norm`: 4 elemanlı dizi `[x, y, w, h]`; `x, y ∈ [0.0, 1.0]`, `w > 0.0`, `h > 0.0`, `x + w <= 1.0 + 1e-6`, `y + h <= 1.0 + 1e-6`.
     - `geo_mode`: `"level_vehicle"` veya `"attitude_compensated"`.
     - `jpeg_size == frame.payload.size()` (`PayloadSizeMismatch`).
     - `payload_sha256`: boş değilse tam 64 hex karakter olmalıdır.

4. **`DETECTION_ACK` (`0x0011`)**:
   ```json
   {
     "event_uuid": "550e8400-e29b-41d4-a716-446655440000",
     "status": "ACCEPTED",
     "gcs_rx_ms": 1732030012500,
     "error_code": "",
     "message": ""
   }
   ```
   - `status ∈ {"ACCEPTED", "DUPLICATE_ACK", "REJECTED"}`. `error_code` ve `message` opsiyoneldir.

5. **`PI_HEALTH` (`0x0020`)**:
   ```json
   {
     "ts_ms": 1732030015000,
     "fps": 22.4,
     "cpu_temp_c": 58.2,
     "cpu_load_pct": 64.0,
     "mem_pct": 48.5,
     "unsynced_count": 0,
     "wifi_rssi_dbm": -62,
     "camera_ok": true,
     "mavlink_ok": true,
     "active_model": "yolo11n",
     "dedup_radius_m": 5.0,
     "camera_mount": {
       "pitch_deg": -75.0,
       "roll_deg": 0.0,
       "yaw_deg": 0.0,
       "frame": "body_fixed"
     }
   }
   ```
   - `fps >= 0.0`, `cpu_load_pct ∈ [0.0, 100.0]`, `mem_pct ∈ [0.0, 100.0]`, `dedup_radius_m >= 0.0`, `camera_mount` geçerli montaj sınırlarında olmalıdır.

6. **`VISION_CMD` (`0x0030`)**:
   ```json
   {
     "cmd_id": "7c9e6679-7425-40de-944b-e07fc1f90ae7",
     "action": "SET_CAMERA_MOUNT",
     "params": {
       "pitch_deg": -75.0,
       "roll_deg": 0.0,
       "yaw_deg": 0.0,
       "frame": "body_fixed"
     }
   }
   ```
   - `action ∈ {"SET_MODEL", "SET_DEDUP_RADIUS", "SET_GEO_MODE", "SET_CAMERA_MOUNT", "PAUSE", "RESUME", "CAPTURE_NOW"}`. `params` her zaman JSON nesnesi olmalıdır (yoksa `{}`).

7. **`VISION_CMD_ACK` (`0x0031`)**:
   ```json
   { "cmd_id": "7c9e6679-7425-40de-944b-e07fc1f90ae7", "accepted": true, "message": "Applied" }
   ```

8. **`ERROR_FRAME` (`0x00FF`)**:
   ```json
   { "code": "INVALID_JSON", "message": "Missing event_uuid", "ref_id": "" }
   ```

9. **Ortak VLM Çıktı Sözleşmesi (`VlmAssessment`, `gcs-sar-pins` ve `gcs-vlm-engine` için)**:
   ```json
   {
     "pozisyon": "yatiyor",
     "hareket_ipucu": "belirsiz",
     "gorunur_yaralanma": "yok",
     "yaralanma_notu": "Belirgin kanama veya acik yara gorulmedi.",
     "cevre_enkaz": "Taslik zemin, cevrede seyrek calilik.",
     "ozet": "Yerde hareketsiz yatan bir kisi goruluyor.",
     "tibbi_tani_degildir": true
   }
   ```
   - `pozisyon ∈ {"yatiyor", "oturuyor", "ayakta", "belirsiz"}`
   - `hareket_ipucu ∈ {"var", "yok", "belirsiz"}`
   - `gorunur_yaralanma ∈ {"var", "yok", "belirsiz"}`
   - `tibbi_tani_degildir` mutlaka `true` olmalıdır (karar destek garantisi).

---

### 5.4. İdempotency ve Store-and-Forward Kontratı

1. **Kimlik Üretimi**: Pi 5, yeni bir tespiti doğruladığı anda tek bir kez `event_uuid` (UUIDv4) üretir ve gönderim denemesinden **önce** yerel SQLite'a (`synced = 0`) yazar. Yeniden denemelerde aynı `event_uuid` korunur; asla deneme başına yeni UUID üretilmez.
2. **Atomik Talep (YKİ Tarafı)**: YKİ `detections` tablosunda `event_uuid TEXT PRIMARY KEY` (veya `UNIQUE`) kısıtlaması kullanır (`SELECT` ardından `INSERT` yarış durumu yapılmaz).
3. **Tekrar İletim Davranışı**:
   - Aynı `event_uuid` ve eşleşen `payload_sha256` (veya payload yoksa eşleşen `vehicle_lat`, `vehicle_lon`, `ts_capture_ms`) gelirse YKİ ikinci pini açmaz ve `DETECTION_ACK(status = "DUPLICATE_ACK")` döner; Pi 5 bunu görünce yerel kaydı `synced = 1` işaretler.
   - Aynı `event_uuid` fakat farklı `payload_sha256` gelirse YKİ sessizce kabul etmez ve `DETECTION_ACK(status = "REJECTED", error_code = "IDEMPOTENCY_CONFLICT")` döner.

---

### 5.5. Coğrafi Konumlandırma (`Piksel → WGS84`) ve 2-Eksen Montaj / Gimbal Matematiği

#### Kamera Kurulum ve Havacılık Açı Konvansiyonu (Açık Tanım)
- **Görüntü koordinatları**: $(0, 0)$ sol-üst köşe, $u \in [0, W]$ sağa artar, $v \in [0, H]$ aşağı artar.
- **İz Düşüm Piksel Noktası**: Kişinin yer temas noktası olan bbox alt-orta noktası kullanılır:
  $$u = \left(x + \frac{w}{2}\right) W, \quad v = (y + h) H$$
- **Kamera Çerçevesi Referansı (`pitch=0°, roll=0°, yaw=0°`)**: Kamera düz ileri bakar (`+X` optik eksen), görüntünün sağı (`+u`) gövde sağını (`+Y`), görüntünün altı (`+v`) gövde altını (`+Z`) gösterir. Kameranın birim piksel ışın vektörü:
  $$\mathbf{r}_{\text{cam}} = \begin{bmatrix} 1 \\[2pt] \dfrac{u - c_x}{f_x} \\[6pt] \dfrac{v - c_y}{f_y} \end{bmatrix}$$
- **`CameraMount` Açı Konvansiyonu (Standart Havacılık ZYX / MAVLink)**:
  - `pitch_deg ∈ [-90°, 90°]`: `0°` = ufuk hizasında düz ileri; **`-90°` = tam dik yere (nadir)** *(bu durumda görüntünün üstü İHA burnuna, sağı İHA sağına bakar)*; **`-75°` = dikten 15° öne eğik**; **`-15°` = yatay burundan 15° aşağı eğik**. İki yorum da çalışma anında `SET_CAMERA_MOUNT` ile tek parametrede değiştirilebilir.
  - `roll_deg ∈ [-90°, 90°]`: 2. aktif eksen (optik eksen etrafında yan yatış; sabit burun montajda varsayılan `0.0°`).
  - `yaw_deg ∈ [-180°, 360°]`: montaj veya pan/gimbal sapma açısı (`0.0°` = İHA burnuyla hizalı).
  - `MountFrame`:
    - `BodyFixed`: İHA gövdesine bağlı sabit/ayarlanabilir montaj (şu anki burun montajı).
    - `EarthStabilized`: 2-eksen stabilize gimbal — roll ve pitch yere/ufka göre sabitlenir, yaw İHA burnu + `mount.yaw_deg` ile döner.
    - `EarthYawStabilized`: 3-eksen mutlak yönlü gimbal — roll, pitch ve yaw doğrudan yer çerçevesine (Kuzey referanslı) göre verilir.

#### Kamera İç Parametreleri (`CameraIntrinsics`)
- `width_px` (`> 0`), `height_px` (`> 0`), `hfov_deg` (`∈ (0, 179)`), `vfov_deg` (`∈ (0, 179)`).
- Opsiyonel kalibre değerler (`fx, fy, cx, cy`): verilmezse (`<= 0`) Pinhole modelinden türetilir:
  $$f_x = \frac{W}{2 \tan(\text{HFOV}/2)}, \quad f_y = \frac{H}{2 \tan(\text{VFOV}/2)}, \quad c_x = \frac{W}{2}, \quad c_y = \frac{H}{2}$$
- **Pi Camera Module 3 Wide Varsayılanı (`1280×720`)**: `hfov_deg = 102.0`, `vfov_deg = 67.0`.

#### Birleşik 3B Işın İzdüşümü (`projectPixelToGround`)
Gövde tutumu standart havacılık Euler ZYX sırası kullanır: $R_{\text{veh}}(\psi, \theta, \phi) = R_z(\psi) R_y(\theta) R_x(\phi)$.  
Kamera montaj/gimbal dönüşü ise nadir (`pitch = -90°`) konumda ikinci eksenin yan yatış kilidine (gimbal lock) düşmemesi için fiziksel İHA gimbal eklem sırasını (`inner pitch`, `outer roll`, `outermost yaw`) kullanır: $R_{\text{mount}}(\psi_m, \theta_m, \phi_m) = R_z(\psi_m) R_x(\phi_m) R_y(\theta_m)$ (`roll_m = 0°` iken ZYX ile özdeştir; `pitch_m = -90°` iken `roll_m > 0` kamerayı iskele/sola `-Y` eğerek batıya kaydırır):
- **`MountFrame::BodyFixed`**:
  $$\mathbf{d}_{\text{NED}} = R_{\text{veh}}(\psi_{\text{veh}}, \theta_{\text{veh,eff}}, \phi_{\text{veh,eff}}) \cdot R_{\text{mount}}(\psi_m, \theta_m, \phi_m) \cdot \mathbf{r}_{\text{cam}}$$
  *(Burada `ProjectionMode::LevelVehicle` seçilirse $\theta_{\text{veh,eff}} = 0,\; \phi_{\text{veh,eff}} = 0$; `ProjectionMode::AttitudeCompensated` seçilirse $\theta_{\text{veh,eff}} = \text{pose.pitch\_deg},\; \phi_{\text{veh,eff}} = \text{pose.roll\_deg}$ kullanılır.)*
- **`MountFrame::EarthStabilized` (2-Eksen Gimbal)**:
  $$\mathbf{d}_{\text{NED}} = R_{\text{mount}}(\psi_{\text{veh}} + \psi_m,\; \theta_m,\; \phi_m) \cdot \mathbf{r}_{\text{cam}}$$
- **`MountFrame::EarthYawStabilized` (3-Eksen Gimbal)**:
  $$\mathbf{d}_{\text{NED}} = R_{\text{mount}}(\psi_m,\; \theta_m,\; \phi_m) \cdot \mathbf{r}_{\text{cam}}$$

**Normalize Ufuk ve Menzil Koruması**:
1. Dünya ışını önce birim vektöre normalize edilir: $\hat{\mathbf{d}} = \mathbf{d}_{\text{NED}} / \|\mathbf{d}_{\text{NED}}\| = [\hat{d}_N, \hat{d}_E, \hat{d}_D]^T$.
2. $\hat{d}_D \le 0.05$ ise ışın ufka çok yakın veya yukarı bakıyordur → `ErrorCode::RayAboveHorizon`.
3. Düz yer düzlemi $z = h_{\text{rel}}$ ile kesişim:
   $$\Delta N = h_{\text{rel}} \frac{\hat{d}_N}{\hat{d}_D}, \quad \Delta E = h_{\text{rel}} \frac{\hat{d}_E}{\hat{d}_D}$$
4. Yatay mesafe $r_g = \sqrt{\Delta N^2 + \Delta E^2} > \text{max\_ground\_range\_m}$ (`varsayılan 1000.0 m`) ise → `ErrorCode::GroundRangeExceeded` (`max_ground_range_m <= 0` ise `InvalidFieldValue`).

#### WGS84 Yerel Küresel Dönüşüm ve Haversine
- Dünya yarıçapı $R_E = 6\,371\,000.0\text{ m}$:
  $$\text{lat} = \text{lat}_0 + \frac{\Delta N}{R_E} \cdot \frac{180}{\pi}, \quad \text{lon} = \text{lon}_0 + \frac{\Delta E}{R_E \cos(\text{lat}_0)} \cdot \frac{180}{\pi}$$
- Kutup bölgeleri (`|lat0| >= 89.9`) ve `NaN/Inf` girdileri `InvalidCoordinate` döndürür; sonuç boylamı `[-180, 180]` aralığına sarılır (antimeridian wrap).
- `haversineDistanceMeters(a, b)`: İki `GeoPoint` arası metre cinsinden büyük daire mesafesi (`InvalidCoordinate` korumalı).

#### Uzamsal Tekrar Eleme (`SpatialDeduplicator`)
- Varsayılan yarıçap `5.0 m` (çalışma anında `setRadiusMeters(r)` ile değiştirilebilir; `r < 0` veya `NaN` ise `InvalidFieldValue`).
- `evaluateAndRegister(GeoPoint candidate, double confidence)`:
  - Kayıtlı hedeflerle Haversine mesafesini ölçer; en yakın hedef `distance_m <= radius_m` ise `{ is_new = false, target_id, distance_m }` döner (yeni tespitin güveni daha yüksekse hedef konumu/güveni güncellenir).
  - Aksi halde yeni `target_id` atayıp kaydeder ve `{ is_new = true, target_id, distance_m = 0.0 }` döner.

---

### 5.6. RTT Saat Senkronizasyonu (`clock_sync.hpp`)

- Dört zaman damgası (`ms`): `t1` (Pi 5 çıkış), `t2` (YKİ varış), `t3` (YKİ yanıt çıkış), `t4` (Pi 5 varış).
- Hesap:
  $$\text{rtt} = (t_4 - t_1) - (t_3 - t_2), \quad \text{offset} = \frac{(t_2 - t_1) + (t_3 - t_4)}{2}$$
- **Anlam**: `gcs_estimated_ms = pi_local_ms + offset_ms`.
- `rtt < 0` veya `t3 < t2` olan bozuk örnekler reddedilir (`InvalidFieldValue`).
- `ClockSyncEstimator` varsayılan `window_size = 5` örnek tutar ve anlık Wi-Fi jitter sıçramalarından etkilenmemek için **medyan ofseti** döndürür.

---

## 6. Code Style (C++20)

- **Dosyalar**: `snake_case.hpp` / `snake_case.cpp`
- **Tipler/Struct/Enum**: `PascalCase` (`GeoPoint`, `CameraMount`, `ErrorCode`)
- **Fonksiyon/Metotlar**: `camelCase` (`projectPixelToGround`, `feed`)
- **JSON Alanları**: `snake_case` (`rel_alt_m`, `vehicle_lat`, `event_uuid`)
- **Örnek İmza Deseni**:

```cpp
namespace sar::geo {

struct GeoPoint {
    double lat_deg{0.0};
    double lon_deg{0.0};
};

[[nodiscard]] Result<GeoPoint> projectPixelToGround(
    const VehiclePose& pose,
    const CameraIntrinsics& camera,
    const CameraMount& mount,
    const PixelPoint& pixel,
    ProjectionMode mode = ProjectionMode::AttitudeCompensated,
    double max_ground_range_m = 1000.0);

} // namespace sar::geo
```

---

## 7. Testing Strategy (GoogleTest + CTest)

Tüm testler `common/tests/` altında toplanır ve `ctest` ile ağ/donanım gerektirmeden çalıştırılır:
1. **`test_types_smoke.cpp`**: Varsayılan değerler (`CameraMount` / `CameraIntrinsics` Pi Camera 3 Wide varsayılanları), `Result<T>` ve `ErrorCode` kapsama doğrulaması.
2. **`test_geo.cpp`**:
   - Nadir montajda (`pitch = -90°`) merkez piksel `(W/2, H/2)` → tam İHA GPS koordinatı (`< 1e-6 m` hata) ve 4 ana yön (`yaw = 0, 90, 180, 270°` ile `-90°` dahil normalize yön).
   - Eğik burun montajı analitik doğrulamaları: `pitch = -75°` ($\Delta N = h \tan 15^\circ$) ve `pitch = -15°` ($\Delta N = h / \tan 15^\circ$).
   - 2. eksen (`roll_deg != 0`) ve `MountFrame::EarthStabilized` 2-eksen gimbal değişmezliği (İHA `±30°` roll / `±25°` pitch yaparken hedef sabit kalır; `BodyFixed + AttitudeCompensated` beklenen farkı üretir).
   - Geniş açı kamera üst kenar pikseli (`pitch = -15°`, `VFOV = 67°`, $v=0$) → `ErrorCode::RayAboveHorizon`; aşırı yatık ışın → `ErrorCode::GroundRangeExceeded`.
   - `rel_alt_m <= 0`, geçersiz `CameraMount`, kutup/antimeridian `±180°` boylam sarma ve Haversine referans mesafesi (`1°` enlem ≈ `111.195 km`).
3. **`test_dedup.cpp`**:
   - `4.99 m` mesafedeki ikinci tespit → mevcut hedefe eşlenir (`is_new == false`).
   - `5.01 m` mesafedeki tespit → yeni hedef oluşturur (`is_new == true`).
   - Yarıçap çalışma anında `10.0 m`'ye çıkarılınca dinamik davranış, `clear()`, yüksek güvenle güncelleme ve negatif yarıçap reddi.
4. **`test_framing.cpp`**:
   - `encodeFrame` → `FrameDecoder` tek parça, 1 baytlık parçalı akış (fragmented TCP) ve tek buffer içinde 3 ardışık çerçeve testi.
   - Kötü magic (`"BAD1"`), desteklenmeyen sürüm (`version = 2`), `header_len == 0` / `> 65536` ve `payload_len > 4194304` için erken ret (bellek taşması yok) + `reset()` ile temiz toparlanma.
   - Python `struct.pack("!4sHHII", ...)` ile birebir eşleşen sabit bayt vektörü testi.
5. **`test_messages.cpp`**:
   - Tüm 8 mesaj tipi + `VlmAssessment` için serialize → deserialize round-trip testi.
   - `DETECTION_EVENT` tek `jpeg_size` doğrulaması, `camera_mount` (`body_fixed`, `earth_stabilized`, `earth_yaw_stabilized`), opsiyonel `target_lat/lon` çifti, `SET_CAMERA_MOUNT` komutu.
   - Zorunlu alan eksikliği (`MissingRequiredField`), tip uyuşmazlığı (`"vehicle_lat": "40"`), aralık dışı değerler (`confidence = 1.5`, `bbox_norm` taşması veya uzunluk != 4), `tibbi_tani_degildir: false` reddi.
   - Bilinmeyen ek JSON alanlarının (`"future_field": 123`) hatasız yoksayılması (ileri uyumluluk).
6. **`test_clock_sync.cpp`**:
   - Bilinen `+2500 ms` saat farkı ve `20 ms` RTT ile doğru ofset hesabı.
   - 5 örneklik pencerede 1 adet `500 ms` Wi-Fi gecikme sıçramasına karşı medyan filtresinin dirençli kalması.
   - Negatif RTT veya `t3 < t2` örneğinin filtrelenmesi.

---

## 8. Boundaries (Sınırlar)

- **Always (Her Zaman Yap)**:
  - Dış veriyi (TCP bayt akışı, JSON, GPS/pose/mount değerleri) yalnızca sınırda doğrula; `Result<T>` döndür.
  - `common/` dizinini Qt/OpenCV bağımsız ve hem MSVC x64 hem GCC 64-bit uyumlu tut.
  - Her değişiklik sonrası `ctest --test-dir build --output-on-failure` çalıştırıp doğrula.
- **Ask First (Önce Sor)**:
  - 16 baytlık ikili başlık düzenini değiştirmek.
  - Mevcut zorunlu JSON alan adlarını veya tiplerini değiştirmek/kaldırmak.
  - `nlohmann/json` ve `googletest` dışında üçüncü parti C++ bağımlılığı eklemek.
- **Never (Asla Yapma)**:
  - Public `sar::` API sınırından dışarı yakalanmamış exception sızdırmak.
  - Güvenilmeyen `header_len`/`payload_len` değerlerine göre sınırsız bellek ayırmak.
  - Başarısız testleri atlamak (`GTEST_SKIP`), silmek veya beklenen sınırları gevşetmek.

---

## 9. Success Criteria (Bitiş Koşulları)

1. `sar_protocol` ve `sar_protocol_tests` Windows MSVC 2022 x64 (`/W4`) altında **sıfır derleme hatası ve sıfır uyarı** ile derlenir.
2. Yukarıdaki 6 test paketinin (`test_types_smoke`, `test_geo`, `test_dedup`, `test_framing`, `test_messages`, `test_clock_sync`) **%100'ü** `ctest` altında hatasız geçer.
3. Bilinen Python `struct.pack("!4sHHII", b"SAR1", 1, 0x0010, ...)` bayt dizisi C++ `FrameDecoder` tarafından hatasız ayrıştırılır ve `DETECTION_EVENT` olarak okunur.

---

## 10. Out of Scope (V2 Backlog'una Ertelenenler)

- TCP `:14560` üzerinde TLS/mTLS şifreleme (V1 kapalı yerel ağda çalışır).
- Protobuf veya MessagePack ikili gövde serileştirme (V1 okunabilirlik ve hata ayıklama için UTF-8 JSON + binary JPEG kullanır).
- Sayısal Yükseklik Modeli (DEM) üzerinde 3B arazi ışın kesişimi (V1 düz yer düzlemi + `relative_alt_m` kullanır).
- Radyal lens distorsiyon katsayılarının (`k1, k2, p1, p2, k3`) `common/` içine alınması (Pi 5 veya YKİ tarafında `undistortPoints` ile ön-düzeltme yapılıp `projectPixelToGround`'a verilmesi öngörülür; gerekirse V2'de opsiyonel alan olarak eklenir).

---

## 11. Resolved Decisions (Çözümlenmiş Tasarım Kararları)

1. **Kamera Montajı ve İleriye Dönük Gimbal Desteği**: Şu an burunda `15°` açıyla yere bakan kamera sabit olsa da açı değişkenliği ve gelecekteki küçük gimbal planı nedeniyle `CameraMount` 2 aktif eksen (`pitch_deg`, `roll_deg`) + `yaw_deg` ofseti + `MountFrame` (`BodyFixed`, `EarthStabilized`, `EarthYawStabilized`) ile açık uçlu tasarlandı ve `SET_CAMERA_MOUNT` komutuyla canlı ayarlanabilir hale getirildi.
2. **Pi 5 Yük Azaltma & Tek JPEG Politikası**: Pi 5 yalnızca tam-kare tek JPEG (`jpeg_size`) + ham poz/bbox verisini yollar; ROI kırpma, VLM çıkarımı ve gerektiğinde YKİ taraflı yeniden konumlandırma tamamen daha güçlü olan YKİ bilgisayarına bırakıldı.
