# PROJECT_CONTEXT.md — SAR İHA & C++ YKİ Ana Referans Belgesi

> **Amaç**: Bu belge projenin tek doğruluk kaynağıdır (Single Source of Truth). Her yeni oturumda tüm geçmişi veya kod tabanını sıfırdan analiz edip token harcamamak için mimari, protokoller, risk önlemleri ve ilerleme durumu burada canlı tutulur.
> **Son Güncelleme**: 2026-12-20 (Faz 1 `sar-protocol` + `pi5-mavlink-bridge`, Faz 2 `gcs-core` + `gcs-sar-pins`, Faz 3 `gcs-vlm-engine` + `scripts/package_windows.ps1`, Faz 4 `companion_pi5/vision_service/` ve Mission Planner seviyesi Failsafe + Canlı Pi 5 MJPEG Kamera + Koyu Çelik Aviyonik tema tamamlandı: 120/120 CTest + 10/10 Python testi, `SarGcs.exe`, `sar_mav_bridge.exe`, `dist/SarGcs_Win64.zip`)

---

## 1. Proje Özeti ve Saha KPI Tablosu

- **Başlık**: Arama ve Kurtarma Operasyonlarında Kullanılacak İnsansız Hava Aracı
- **Donanım Platformu**: F450 gövde, 920 kV 2212 motorlar, **Pixhawk 2.4.8 (ArduCopter)**, **M8N GPS**, Flysky i6 kumanda, **Raspberry Pi 5 (Raspberry Pi OS 64-bit)**, **Pi Camera Module 3 Wide (720p)**.

| KPI | Hedeflenen Değer | Yazılım / Mimari Karşılığı |
|---|---|---|
| **Pi 5 Çıkarım Hızı** | Uçuşta 720p'de **≥ 15 FPS** | Kamera okuma, YOLO11 çıkarımı ve TCP/UDP ağ akışı ayrı thread/process'lerde |
| **Tespit Doğruluğu** | İHA bakışlı sette **mAP@0.5 ≥ %60** | VisDrone tabanlı ince ayarlı YOLO11n / YOLO11m karşılaştırması |
| **Konumlandırma Hatası** | Ortalama **≤ 10 m** | Monotonic zaman damgalı GPS + `relative_alt` + `yaw` dönüşümü + lens kalibrasyonu |
| **Tekrar Eden Pin Oranı** | **≤ %10** (5 m yarıçap) | Zamansal doğrulama (ardışık kare filtresi) + Haversine kümeleme (`R = 5 m`) |
| **Aktarım & Menzil** | Tespit → Pin **≤ 5 sn**, Wi-Fi **≥ 100 m** | UDP telemetri + uzunluk-önekli TCP olay akışı + akıllı kırpılmış JPEG + RTT saat eşleme |
| **Bağlantı Kopması (B Planı)** | Sıfır tespit kaybı | Pi 5 üzerinde SQLite Store-and-Forward kuyruğu + `UUID` tabanlı `ACK` |
| **Yerel Dil Modeli (VLM)** | **Gemma 4 E4B**, **≤ 30 sn/fotoğraf**, **≥ %70** uyum | YKİ ile paketli `llama-server`, sabit JSON şeması / GBNF, asenkron işçi |
| **Bütünleşik Sistem** | Uçtan uca tamamlanma **≥ %80** | Watchdog, yeniden bağlanma, offline harita önbelleği, SITL doğrulama |

---

## 2. Kesinleşmiş Teknoloji Yığını ve Karar Günlüğü (Decision Log)

| Tarih | Karar Alanı | Seçilen Yaklaşım | Gerekçe & Notlar |
|---|---|---|---|
| **2026-11-19** | **1. YKİ Arayüzü** | **C++20 + Qt 6 Widgets** (`CMake` + `Ninja`) | `QDockWidget` ile modüler mühendislik yerleşimi, düşük RAM/GPU tüketimi, `QPainter` ile deterministik PFD/HUD çizimi ve kolay Windows dağıtımı (`windeployqt`). |
| **2026-11-19** | **2. Pi 5 Vision & Köprü** | **C++ MAVLink Köprüsü + Python Ultralytics YOLO11** | Ekip Raspberry Pi OS 64-bit üzerinde YOLO11n ile **40 FPS** ölçtü (YOLO11m ~30 FPS). Ek NCNN dönüşüm karmaşıklığına başlangıçta girilmeyecek; MAVLink/SQLite/ağ katmanı hızlı ve deterministik C++'ta kalacak, YOLO11 Python servisi yerel UDP (`127.0.0.1:14540`) üzerinden telemetri alacak. (Uçuş yükünde FPS < 15 düşerse NCNN opsiyonel fallback.) |
| **2026-11-19** | **3. Yerel VLM Paketleme** | **Gömülü `llama-server.exe` + Gemma 4 E4B GGUF** | YKİ'yi kuran her PC'de Ollama veya internet gerekmeden tak-çalıştır (turnkey) çalışacak. Qt `QProcess` üzerinden `127.0.0.1` loopback HTTP API ile konuşur; VLM ayrı süreçte olduğu için çökse bile YKİ kesintisiz devam eder. |
| **2026-11-19** | **4. Otopilot & YKİ Kapsamı** | **Pixhawk 2.4.8 (ArduCopter) Tam YKİ** | Mission Planner yerine geçebilecek tam telemetri, PFD/HUD, uçuş modu/ARM/RTL/LOITER/LAND komutları, parametre & geofence yönetimi ve arama-kurtarma harita/pin/VLM iş akışı tek yazılımda birleştirilecek. |
| **2026-11-19** | **5. Offline Harita Motoru** | **Seçenek A — Saf C++ `QPainter` Slippy-Tile Harita Widget'ı** | `QtWebEngine`/Chromium olmadan, yerel disk/SQLite tile önbelleği + İHA ikonu, uçuş izi, geofence ve SAR pin katmanı; 12 GB RAM'de Gemma 4 E4B ile aynı anda düşük bellek tüketimiyle akıcı çalışır. |
| **2026-11-19** | **6. V1 / V2 Kapsam Ayrımı** | **V1 Operasyonel YKİ + SAR Çekirdeği; Donanım Sihirbazları V2'ye** | V1: canlı harita, rota, geofence, PFD/HUD, telemetri, uçuş modu/ARM/RTL/LOITER/LAND, waypoint görev yükleme, parametre okuma/yazma, MAVLink konsol, SAR pin/pop-up/VLM/CSV. V2'ye ertelenenler: Pixhawk firmware flashlayıcı, 6-eksen ivmeölçer/pusula kalibrasyon sihirbazı, opsiyonel canlı video akışı. |
| **2026-11-19** | **7. 2-Eksen Ayarlanabilir Kamera & Gimbal Hazırlığı** | **`CameraMount` (`pitch_deg`, `roll_deg`, `yaw_deg` + `MountFrame`)** | Sabit burun montajından (15° açılı) gelecekteki 2/3-eksen gimbal geçişine kadar protokol değişmeden çalışır; `SET_CAMERA_MOUNT` ile YKİ'den canlı ayarlanır. |
| **2026-11-19** | **8. Pi 5 Yük Azaltma** | **Tek Tam-Kare JPEG + YKİ Taraflı Kırpma & Yeniden İzdüşüm** | Pi 5 üzerinde ikinci JPEG kırpma/kodlama yapılmaz (`jpeg_size`); ham poz + `camera_mount` + `bbox_norm` + tek JPEG YKİ'ye gönderilir, ROI kırpma ve ağır işlemler YKİ'de yapılır. |
| **2026-11-19** | **9. Esnek Çoklu Bağlantı (Multi-Transport)** | **UDP + Serial Micro-USB + TCP (`gcs-core` & `pi5-mavlink-bridge`)** | `pi5-mavlink-bridge`: Pixhawk'a yalnızca `TELEM2` UART (`/dev/ttyAMA0`) değil, **doğrudan Micro-USB (`/dev/ttyACM0` / `/dev/ttyUSB0`)** ve **Wi-Fi telemetri / ağ (UDP/TCP)** kaynaklarından da bağlanabilir. `gcs-core`: YKİ tarafında tek tıkla değiştirilebilen **UDP** (Pi 5 Wi-Fi / harici Wi-Fi telemetri / SITL), **Serial / Micro-USB** (`COMx`, `Qt6::SerialPort`) ve **TCP** (SITL / Wi-Fi TCP köprüsü) + `QSettings` profil kaydı. |
| **2026-11-19** | **10. Harita Merkezi & Arayüz Dili** | **Varsayılan Merkez (`40.905125, 29.277744`) + Katman Seçici + Hibrit TR/EN** | Varsayılan harita merkezi Varsayılan Merkez (Pendik, zoom `16`, Esri Uydu; tek tıkla OSM/OpenTopoMap geçişi). Arayüz menü/etiketleri Türkçe, ArduCopter uçuş modları ve havacılık kısaltmaları (`ARM`, `RTL`, `LOITER`, `HDOP`, `AGL`) standart İngilizce. |
| **2026-11-20** | **11. Görsel Tasarım Sistemi** | **Monokrom Akademik Mühendislik Teması (`#0E0E0E` / `#F0F0F0` / `#2E2E2E`)** | AI şablonu mavi/lacivert gradyanlar kaldırıldı; siyah-beyaz-gri yüksek kontrastlı enstrüman paleti, keskin `0–2 px` kenarlar, ters beyaz birincil eylemler ve yalnızca emniyet alarmları (`ARMED`, `LINK LOST`, `Force ARM`, `LAND`, `[CRIT]`) için `#C44545` kırmızı ayrımı. Gelecek `gcs-sar-pins` ve `gcs-vlm-engine` panelleri bu temayı devralır. |

> **Windows Derleme Ortamı Notu (x64 Zorunluluğu)**: Qt `C:\Qt\6.8.3\msvc2022_64` (64-bit) kurulu olduğu için tüm Windows MSVC derlemeleri mutlaka x64 ortamında (`Launch-VsDevShell.ps1 -Arch amd64 -HostArch amd64` veya `vcvars64.bat`) yapılmalıdır; varsayılan 32-bit `HostX86\x86\cl.exe` kullanılmayacaktır.

---

## 3. Uçtan Uca Sistem Mimarisi

```text
┌────────────────────────────────────────────────────────────────────────────┐
│                              İHA (Hava Tarafı)                             │
│                                                                            │
│  [Pixhawk 2.4.8 (ArduCopter) + M8N GPS + Flysky i6 Alıcı]                  │
│          │  UART TELEM2 (MAVLink v2, 921600/115200 baud, 5V BAĞLANMAZ)     │
│          ▼                                                                 │
│  ┌───────────────────────── Raspberry Pi 5 (64-bit) ─────────────────────┐ │
│  │ 1. C++ MAVLink Köprüsü (sar_mav_bridge)                               │ │
│  │    ├─► Yerel UDP (127.0.0.1:14540) ──► Python Vision/Geo Servisi      │ │
│  │    └─► Wi-Fi UDP (<GCS_IP>:14550)  ──► YKİ Telemetri & Komut          │ │
│  │                                                                       │ │
│  │ 2. Python Vision & Geo Servisi (sar_vision_py)                        │ │
│  │    Picamera2 (720p, AfMode=Manual, LensPos=0.0)                       │ │
│  │    ─► Ultralytics YOLO11n/m ─► Zamansal Filtre ─► Timestamp Sync      │ │
│  │    ─► Piksel→WGS84 (relative_alt + yaw + kalibrasyon) ─► 5m Dedup     │ │
│  │    ─► JPEG (tam kare + kırpılmış ROI) ─► SQLite Kuyruğu + TCP İstemci │ │
│  │                                                                       │ │
│  │ 3. Store-and-Forward & Sağlık İzleyici                                │ │
│  │    SQLite (synced=0/1) ─► TCP :14560 ─► YKİ'den ACK(uuid) gelince 1   │ │
│  └──────────────────────────────────┬────────────────────────────────────┘ │
└─────────────────────────────────────┼──────────────────────────────────────┘
                                      │ Wi-Fi Link (Tercihen 5 GHz, ≥ 100 m)
          ┌───────────────────────────┼───────────────────────────┐
          │ Kanal 1: UDP :14550       │ Kanal 2: TCP :14560       │ Kanal 3 (Opsiyonel)
          │ MAVLink v2 Telemetri/Cmd  │ SAR Olay + JPEG + ACK     │ Düşük Bitrate Video
          ▼                           ▼                           ▼
┌────────────────────────────────────────────────────────────────────────────┐
│               YER KONTROL İSTASYONU (Windows, C++20 + Qt 6 Widgets)        │
│                                                                            │
│  [Comms]   MavlinkManager (UDP/Serial) │ SarBridgeServer (TCP) │ ClockSync │
│  [Storage] SessionDB (SQLite) │ OfflineTileCache (MBTiles/Disk) │ CSV Exp  │
│  [AI/VLM]  VlmSupervisor (QProcess: runtime/llama/llama-server.exe)        │
│            └─► Async HTTP Queue ─► Gemma 4 E4B (Sabit Alanlı JSON Çıktısı) │
│  [UI]      Offline Harita & Pinler │ PFD/HUD │ Pin Pop-up & Doğrulama      │
│            ArduCopter Komut/Mod/Parametre/Mission │ Pi 5 Sağlık & Deney    │
└────────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Haberleşme ve Protokol Taslağı

### Kanal 1 — MAVLink v2 (UDP `:14550` veya Saha Öncesi USB/Serial)
- **Yön**: Çift yönlü (Pixhawk ↔ Pi 5 `sar_mav_bridge` ↔ YKİ).
- **Akış Hızları (Önerilen MAVLink Stream Rates)**:
  - `ATTITUDE` (10–20 Hz), `GLOBAL_POSITION_INT` (5–10 Hz), `VFR_HUD` (5–10 Hz), `SYS_STATUS` / `BATTERY_STATUS` (2 Hz), `GPS_RAW_INT` (2 Hz), `HEARTBEAT` (1 Hz), `STATUSTEXT` (olay bazlı).
- **YKİ Komutları (ArduCopter)**:
  - Uçuş Modu değiştirme (`STABILIZE`, `ALT_HOLD`, `LOITER`, `RTL`, `LAND`, `AUTO`, `GUIDED`), `ARM`/`DISARM` (çift onaylı güvenlik kilidi), `MISSION` yükleme/indirme, `PARAM_REQUEST_LIST`/`PARAM_SET`, `FENCE` (elektronik uçuş sınırı) kontrolü.

### Kanal 2 — SAR Olay, Senkronizasyon ve Kontrol Kanalı (TCP `:14560`)
- **Çerçeve Formatı**: `[16 bayt big-endian başlık: "SAR1" + version + msg_type + header_len + payload_len][JSON header UTF-8][Tek JPEG binary payload]`
- **Mesaj Tipleri**:
  - `TIME_SYNC_REQ` / `TIME_SYNC_RESP`: RTT tabanlı saat ofseti hesabı (internetsiz sahada **≤ 5 sn** gecikmeyi bilimsel olarak doğru ölçmek için).
  - `DETECTION_EVENT`: `event_uuid`, `track_id`, `ts_capture_ms`, `ts_send_ms`, `vehicle_lat`, `vehicle_lon`, `rel_alt_m`, `yaw_deg`, `roll_deg`, `pitch_deg`, `target_lat/lon` (ops.), `camera_mount`, `confidence`, `bbox_norm[4]`, `geo_mode` (`level_vehicle` / `attitude_compensated`), `model_name`, `jpeg_size`, `payload_sha256`.
  - `DETECTION_ACK`: `event_uuid`, `status` (`ACCEPTED` / `DUPLICATE_ACK` / `REJECTED`).
  - `PI_HEALTH`: `fps`, `cpu_temp_c`, `cpu_load_pct`, `mem_pct`, `unsynced_count`, `wifi_rssi_dbm`, `camera_ok`, `mavlink_ok`, `active_model`, `dedup_radius_m`, `camera_mount` (1 Hz).
  - `VISION_CMD` / `VISION_CMD_ACK`: `SET_MODEL`, `SET_DEDUP_RADIUS`, `SET_GEO_MODE`, `SET_CAMERA_MOUNT`, `PAUSE`, `RESUME`, `CAPTURE_NOW`.

### Kanal 3 — Opsiyonel Canlı Video (UDP/RTSP, Düşük Öncelik)
- Tespit ve telemetri kanallarını boğmamak için varsayılan düşük bitrate (örn. 640×360 @ 10 FPS) ve YKİ'den tek tıkla aç/kapat.

---

## 5. Turnkey Paketleme & Dağıtım Tasarımı (Gemma 4 E4B Hazır)

YKİ'yi kuran hiçbir geliştirme aracı yüklü olmayan temiz bir Windows 10/11 x64 bilgisayarda (Qt, VS, Python, Ollama veya VC++ Redistributable kurulumu gerekmeden) doğrudan çalıştırılabilmesi için dağıtım dizini şu taşınabilir yapıda paketlenir:

```text
SarGcs_Win64/
├── SarGcs.exe                  # C++20 Qt 6 Widgets uygulaması (yalnız Release)
├── Qt6*.dll / platforms/ ...   # windeployqt6 --release çıktısı (sqldrivers/qsqlite.dll dahil)
├── vcruntime140*.dll, msvcp140*.dll, concrt140.dll  # App-Local MSVC 2022 CRT (Redist kurulumsuz)
├── sar_mav_bridge.exe          # Opsiyonel: Windows SITL/test MAVLink köprü aracı
├── runtime/
│   └── llama/
│       ├── llama-server.exe    # llama.cpp win-vulkan-x64 resmi ikilisi
│       └── *.dll               # Yalnızca çalışma zamanı DLL'leri (llama/mtmd/ggml*/libomp)
├── models/
│   └── gemma4-e4b/
│       ├── gemma-4-E4B-it-*.gguf
│       └── mmproj-*.gguf       # Multimodal vision projector
└── data/
    ├── tiles.sqlite            # Uçuş öncesi indirilmiş internetsiz harita önbelleği (ops.)
    ├── map_tiles/              # Alternatif yerel harita karo önbelleği
    └── sessions/               # SQLite uçuş logları ve yakalanan görüntüler
```

### Sıfır Kurulumlu Taşınabilir Paket Betiği (`scripts/package_windows.ps1` — Faz 3 Hedefi)
Tüm çekirdek modüller tamamlandıktan sonra Faz 3'te eklenecek tek komutlu paketleme betiği şu adımları otomatikleştirir:
1. **`Release` Derleme**: Debug DLL'leri dağıtılmadan `CMakePresets.json` içindeki `windows-x64-release` preset'iyle temiz `SarGcs.exe` (+ opsiyonel `sar_mav_bridge.exe`) derler.
2. **Qt & App-Local MSVC CRT Toplama**: `windeployqt6 --release` çalıştırır ve VS 2022 Redistributable klasöründen `vcruntime140.dll`, `vcruntime140_1.dll`, `msvcp140*.dll`, `concrt140.dll` dosyalarını uygulama yanına koyar (hedef PC'de ek kurulum gerektirmez).
3. **VLM & Çevrimdışı Veri Paketleme**: `gcs_cpp/third_party/llama/` içinden yalnız `llama-server.exe` + gerekli `llama.dll`, `mtmd.dll`, `ggml*.dll`, `libomp.dll` dosyalarını, varsa `models/gemma4-e4b/*.gguf` ağırlıklarını ve internetsiz demo için hazır `tiles.sqlite` harita önbelleğini paketler.
4. **Çıktı & Opsiyonel Demo Modu**: USB/kopyalamaya hazır `dist/SarGcs_Win64/` klasörü ile tek `.zip` arşivi üretir; gerçek Pixhawk/Pi 5 olmadan jüri/demo PC'sinde çalışması istenirse Python kurulumsuz tek `.exe` demo simülatör paketlemesi opsiyonel olarak eklenebilir.

### Donanım & Hız Optimizasyonu (Özellikle Mevcut 12 GB RAM + 940MX 2 GB VRAM Laptop İçin)
1. **Vulkan + CPU Hibrit Çalışma**: `llama-server` Vulkan backend'i modern GPU'lu laptoplarda otomatik hızlanma sağlar; 2 GB VRAM'li 940MX veya GPU'suz PC'lerde bellek taşmaması için `-ngl` katman sayısı donanıma göre ayarlanır / CPU fallback kullanılır.
2. **Akıllı ROI Kırpma**: Gemma 4 E4B'ye 1280×720 tam kare yerine, YOLO11 bbox'ının etrafını bağlamıyla kapsayan **384×384 veya 512×512** boyutlu kırpılmış görüntü gönderilir; hem VLM hızı **≤ 30 sn** içinde tutulur hem de küçük kişi daha net görünür.
3. **Sabit Şema (GBNF / JSON Schema)**: Halüsinasyonu ve format bozulmasını engellemek için çıkış 4 zorunlu alana kilitlenir:
   - `pozisyon`: `yatıyor | oturuyor | ayakta | belirsiz`
   - `hareket_ipucu`: `var | yok | belirsiz`
   - `gorunur_yaralanma`: `var | yok | belirsiz` + kısa betimleme
   - `cevre_enkaz`: kısa çevresel betimleme (su, moloz, bitki örtüsü vb.)
   - UI'da sabit uyarı etiketi: *"Otomatik durum betimlemesi (tıbbi tanı değildir — nihai karar sahadaki ekibindir)."*

---

## 6. Kritik Saha Riskleri ve Teknik Önlemler

1. **2.4 GHz RF Çakışması (Flysky i6 ↔ Wi-Fi)**:
   - Flysky i6 `2.4 GHz` kullanır. Pi 5 ile YKİ arasındaki Wi-Fi köprüsü mümkünse **5 GHz** bandında ve harici yüksek kazançlı anten/AP ile kurulmalıdır (`≥ 100 m` menzil ve sıfır kumanda paraziti).
2. **Pi Camera Module 3 Wide Odağı ve Lens Distorsiyonu**:
   - Titreşim VCM oto-odağı bozar → `AfMode=Manual`, `LensPosition=0.0` (sonsuz odak) zorunlu.
   - 120° geniş açıda kenar bozulmasını azaltmak için satranç tahtasıyla tek seferlik kamera kalibrasyonu (`K`, `dist_coeffs`) alınıp `undistortPoints` ile piksel→ışın vektörü hesaplanacaktır.
3. **Piksel → WGS84 Konumlandırma**:
   - Yalnızca AMSL GPS irtifası 5–15 m sapabilir → daima `GLOBAL_POSITION_INT.relative_alt` (AGL) + `ATTITUDE.yaw` kullanılır.
   - Bilimsel artı: Önerideki *nadir (yere dik)* varsayımı ile `roll/pitch` kullanan *tilt-compensated* mod arası geçiş anahtarı koyulup saha testinde iki modun hatası (m) karşılaştırılabilir.
4. **Pixhawk 2.4.8 (FMUv2) 1 MB Flash Sınırı**:
   - Klon Pixhawk 2.4.8 kartlarda 1 MB flash limiti nedeniyle güncel ArduCopter sürüm seçimi (ör. `fmuv2` uygun yapı) Mission Planner veya kendi YKİ üzerinden tek seferlik dikkatle doğrulanmalıdır.
5. **UART Güç Koruması**:
   - Pixhawk `TELEM2` ↔ Pi 5 GPIO UART bağlantısında sadece `TX`, `RX`, `GND` bağlanır; **5V pini kesinlikle bağlanmaz** (Pi 5 kendi 5V/5A UBEC beslemesini kullanır).

---

## 7. Hedef Monorepo Yapısı

```text
<REPO_ROOT>\
├── AGENTS.md                  # Kalıcı ajan kuralları ve proje özeti
├── PROJECT_CONTEXT.md         # Bu dosya (mimari, protokol, ilerleme hafızası)
├── docs/
│   └── SETUP_WINDOWS.md       # Sıfırdan Windows + C++/Qt6 + llama-server kurulum rehberi
├── spec/
│   ├── capability-map.md      # Modül haritası ve bağımlılık inşa sırası
│   └── SPEC-*.md              # Modül bazlı V1 spesifikasyonları (sar-protocol vb.)
├── common/                    # Paylaşılan C++20 geo-math (WGS84/Haversine) ve protokol testleri
├── companion_pi5/
│   ├── mavlink_bridge/        # C++20 UART <-> UDP MAVLink v2 router
│   └── vision_service/        # Python Picamera2 + Ultralytics YOLO11 + Geo + SQLite Sync
├── gcs_cpp/
│   ├── CMakeLists.txt
│   ├── core/                  # MavlinkManager, SarBridgeServer, SessionDb, TileCache
│   ├── vlm/                   # VlmSupervisor (QProcess llama-server) + Async Queue
│   └── ui/                    # MainWindow (Dock), OfflineMapWidget, PfdHudWidget, PinPopup
└── sim/                       # Donanımsız geliştirme için mock Pi 5 + ArduPilot SITL yardımcıları
```

---

## 8. Faz Bazlı İlerleme Takibi

- [x] **Faz 0 — Analiz, Kalıcı Hafıza ve Geliştirme Ortamı Hazırlığı**
  - [x] SAR İHA gereksinim & risk analizi
  - [x] `AGENTS.md` ve `PROJECT_CONTEXT.md` kalıcı hafıza dosyalarının oluşturulması
  - [x] `docs/SETUP_WINDOWS.md` sıfırdan Windows kurulum rehberinin yazılması
  - [x] `addyosmani/agent-skills` eklentisinin kurulması
  - [x] Kullanıcının `obra/superpowers` eklentisini Marketplace kartından kurması
  - [x] Kullanıcının Windows C++/Qt 6 toolchain + `llama-server` kurulumunu tamamlaması (MSVC 2022, Ninja, Qt 6.8.3 `msvc2022_64`, `llama-server.exe` Vulkan hazır; Gemma 4 E4B `.gguf` dosyaları `gcs-vlm-engine` aşamasında eklenecek)
- [x] **Faz 1 — Spec, Protokol & Çekirdek Geometri/Haberleşme**
  - [x] `spec/capability-map.md` modül haritası ve inşa sırası
  - [x] `spec/SPEC-sar-protocol.md` (SAR TCP `:14560`, 2-eksen kamera/gimbal geo-math, RTT clock sync, VLM JSON şema)
  - [x] `tasks/plan.md` & `tasks/todo.md` (`sar-protocol` TDD uygulama planı ve görev listesi)
  - [x] `common/` C++20 `sar_protocol` kütüphanesi (2-eksen geo-math + 5 m dedup + TCP framing + JSON codecs + RTT ClockSync) + 32/32 GoogleTest birim testi
  - [x] `companion_pi5/mavlink_bridge/` C++20 MAVLink v2 esnek köprü (`TELEM2` UART / Micro-USB / Wi-Fi UDP/TCP ↔ `:14540`, `:14550`, `:14542` UDP JSON RPC; `18/18` `sar_mav_bridge_tests` / `95/95` tam CTest, `50/50` Qt-siz headless CTest, canlı `mock_arducopter.py` loopback doğrulandı; fiziksel Pi 5 Linux GCC & `TELEM2` donanım testi bekliyor)
- [x] **Faz 2 — Tam Teşekküllü C++ / Qt 6 Widgets YKİ Çekirdeği (SITL ile Test)**
  - [x] `spec/SPEC-gcs-core.md` onaylandı (Varsayılan Merkez merkez, Esri/OSM/Topo geçişi, hibrit TR/EN, UDP/Serial/TCP)
  - [x] `tasks/plan.md` & `tasks/todo.md` (`gcs-core` 8 görevlik TDD uygulama planı)
  - [x] MAVLink v2 bağlantı yöneticisi (UDP + Serial Micro-USB + TCP), canlı PFD/HUD, onay kilitli uçuş modu/`ARM`/`DISARM`/`Force ARM`/`RTL`/`LAND` komutları, Parametre (`.param`), Görev (`MISSION_ITEM_INT`) & Geofence (`FENCE_*`) panelleri + WAL SQLite/CSV kayıt (`SessionDatabase`) + `sim/mock_arducopter.py` (77/77 CTest: 32 `sar_protocol` + 45 `gcs_core`, 0 MSVC `/W4` uyarısı, `SarGcs.exe`)
  - [x] Saf C++ `QPainter` offline harita widget'ı (Varsayılan Merkez `40.905125, 29.277744`, Esri Uydu/OSM/OpenTopoMap tek tıkla geçiş, `tiles.sqlite` önbellek + katı çevrimdışı modu, İHA ikonu, uçuş izi, `IMapOverlay` ve `MainWindow::addRightDockWidget()` uzantı kancaları)
  - [x] SAR TCP `:14560` sunucusu + Pin Katmanı + Pin Pop-up penceresi (`gcs-sar-pins`: `SarDetectionStore`, `SarBridgeServer`, `DetectionPinOverlay`, `PinPopupDialog`, 3 sekmeli monokrom `SarPanel` — 2-eksen montaj/gimbal `SET_CAMERA_MOUNT`, GT & Saha KPI + CSV dışa aktarım, `sim/mock_pi5_vision.py`; `109/109` tam CTest + canlı E2E doğrulandı; fiziksel Pi 5 Wi-Fi saha testi bekliyor)
- [x] **Faz 3 — Turnkey Gemma 4 E4B Entegrasyonu ve Paketleme**
  - [x] `VlmSupervisor` (`QProcess` ile otomatik `llama-server` başlatma/izleme, fail-safe B Planı; **varsayılan kapalı**, araç çubuğunda `VLM: Kapalı/Aktif` düğmesi; `--device none -fit off -np 1 --cache-ram 0 --reasoning off --reasoning-budget 0` ile Intel HD 620 Vulkan çökmesi ve Gemma 4 thinking sorunu giderildi) + `VlmWorker` asenkron HTTP kuyruğu + `cropRoiToJpeg` & 3 renkli triyaj (`kirmizi` = Acil, `sari` = Geciktirilebilir, `yesil` = Bekleyebilir) + `risk_analizi` + `messages.cpp` `"yatıyor"`/`"yatiyor"` SQLite uyumluluk düzeltmesi (`gcs_cpp/vlm/`, `DetectionPinOverlay`, `PinPopupDialog` manuel triyaj düzeltme, `SarPanel`; `123/123` CTest)
  - [x] Gerçek `gemma-4-E4B-it-Q4_K_M.gguf` + `mmproj-F16.gguf` canlı testi doğrulandı (`i5-7200U` CPU: yükleme `20.67 sn`, çıkarım `64.90 sn`, 6/6 JSON alanı tam) + `scripts/package_windows.ps1` (`runtime/llama/` + `models/gemma4-e4b/` korumalı paketleme → `dist/SarGcs_Win64.zip`)
- [x] **Faz 4 — Raspberry Pi 5 Python YOLO11 + Geo + Store-and-Forward Entegrasyonu**
  - [x] `companion_pi5/vision_service/sar_vision/` (`Picamera2` `AfMode=Manual`/`LensPosition=0.0` + Ultralytics `YOLO11` + ardışık kare zamansal filtre + `127.0.0.1:14540` MAVLink UDP poz interpolasyonu + 2-eksen WGS84 + 5 m dedup + SQLite WAL Store-and-Forward + çoklu `gcs_hosts` + otomatik Tailscale peer keşfi TCP `:14560` `SAR1` istemcisi + adaptif 720p 20–30 FPS MJPEG `/stream.mjpg`, `/status`, `/config`, `SET_STREAM_CONFIG` + `setup_pi5_turnkey.sh` tek komutluk kurulum)
  - [x] `sar_mav_bridge` `extra_out_uris` tam çift yönlü (router/Tailscale/RF seri modül desteği, izole parser context) (`123/123` CTest; `14/14` `test_sar_vision.py`; fiziksel Pi 5 kamera, telefon/Tailscale ve RF donanım testi bekliyor)
- [ ] **Faz 5 — Saha Testleri & Deney Metrik Dışa Aktarımı**
  - [ ] YKİ içi deney değerlendirme aracı (FPS, gecikme, konum hatası ort±ss, %70 VLM uyum CSV raporu)
  - [ ] Kampüs saha uçuşları ve kalibrasyon
