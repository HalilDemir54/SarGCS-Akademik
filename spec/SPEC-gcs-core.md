# Spec: gcs-core — V1

- **Module ID**: `gcs-core`
- **Status**: `approved`
- **Depends on**: `sar-protocol` (`common/`)
- **Consumers**: `gcs-sar-pins`, `gcs-vlm-engine`
- **Capability Map**: [capability-map.md](./capability-map.md)

---

## Varsayımlar (Assumptions Surfaced)

1. **Qt 6 Modül Yığını (`QtWebEngine` YOK)**: Uygulama yalnızca `C:\Qt\6.8.3\msvc2022_64` içinde halihazırda kurulu olan `Qt6::Widgets`, `Qt6::Network`, `Qt6::SerialPort`, `Qt6::Sql` (`QSQLITE`) ve `Qt6::Test` modüllerini kullanacaktır. 12 GB RAM üzerinde yerel Gemma 4 E4B ile birlikte akıcı çalışabilmek için harita saf C++ `QPainter` Slippy-Tile motoru olarak yazılacaktır (Chromium/`QtWebEngine` yok).
2. **MAVLink v2 C Başlıkları (`FetchContent`)**: Resmi `mavlink/c_library_v2` deposu (`ardupilotmega/mavlink.h`, sabit commit `d64fc6de53da2ac20b7c747a54bf656803aaa9a4`) CMake `FetchContent` ile çekilir ve üçüncü parti C başlıklarından MSVC `/W4` uyarısı sızmaması için hedefe `SYSTEM` include dizini olarak eklenir.
3. **Esnek Çoklu Bağlantı (Multi-Transport)**: YKİ hem Pi 5 köprüsüne hem harici Wi-Fi telemetri modüllerine hem de doğrudan Pixhawk 2.4.8 Micro-USB'ye tak-çalıştır bağlanabilmek için **3 taşıyıcıyı** ilk günden destekler:
   - **UDP**: Yerel port dinleme (`0.0.0.0:14550`, gelen ilk telemetri kaynağının IP:port adresini otomatik öğrenme) veya sabit hedef `<ip>:<port>`.
   - **Serial / Doğrudan Pixhawk Micro-USB**: `Qt6::SerialPort` ile anlık `COMx` taraması ve seçilebilir baud (`57600`, `115200`, `230400`, `500000`, `921600`).
   - **TCP İstemcisi**: `<ip>:<port>` (ör. ArduPilot SITL `:5760` veya ESP/Wi-Fi TCP telemetri köprüsü).
4. **Donanımsız Canlı Test (`sim/mock_arducopter.py`)**: Fiziksel Pixhawk veya Raspberry Pi 5 bağlı değilken tüm telemetri, PFD/HUD, waypoint yükleme, parametre okuma/yazma ve uçuş modu akışlarını canlı doğrulamak için Python 3.14 ile çalışan gerçek bir MAVLink v2 ArduCopter simülatörü (`sim/mock_arducopter.py`, UDP `:14550` ve TCP `:5760`) bu modülle birlikte geliştirilecektir.
5. **Temiz Genişletme Yuvaları**: Sıradaki modüller olan `gcs-sar-pins` (SAR TCP `:14560` pin katmanı) ve `gcs-vlm-engine` (Gemma 4 E4B) sonradan `OfflineMapWidget` veya `MainWindow` kodunu baştan yazmadan takılabilsin diye `IMapOverlay`, sağ kenar `QDockWidget` yuvası ve `SessionDatabase` şema sürümleme kancaları baştan tanımlanır.

---

## 1. Objective (Amaç ve Kapsam)

Mission Planner'ın yerini alacak; **Pixhawk 2.4.8 (ArduCopter)** ile tam çift yönlü haberleşen, uçuş sırasında düşük gecikmeli telemetri/PFD sunan, uçuş öncesi alan önbelleklemesiyle **tamamen internetsiz (offline)** harita üzerinde İHA rotası, geofence ve görev planı gösteren, parametre & waypoint yönetimi yapan ve tüm oturumu **SQLite + CSV** olarak kaydeden **C++20 + Qt 6 Widgets** Yer Kontrol İstasyonu çekirdeğini inşa etmektir.

---

## 2. Tech Stack

- **Dil & Standart**: C++20 (`MSVC 2022 x64 /W4 /utf-8 /permissive-`)
- **UI & Sistem Çerçevesi**: Qt 6.8.3 LTS (`Widgets`, `Network`, `SerialPort`, `Sql`, `Test`)
- **Derleme**: CMake `>= 3.24` + Ninja
- **İç Bağımlılık**: `sar::protocol` (`common/`) — ortak `GeoPoint` tipleri ve Haversine/coğrafi yardımcılar
- **Dış Bağımlılıklar (`FetchContent`, sabit revizyonlar)**:
  - `mavlink/c_library_v2` (commit `d64fc6de53da2ac20b7c747a54bf656803aaa9a4`, `ardupilotmega` diyalekti)
  - `google/googletest` (`v1.15.2`, kök `CMakeLists.txt` içinde zaten mevcut)

---

## 3. Commands (Windows x64 Derleme ve Test Komutları)

```powershell
# 1. 64-bit MSVC ortamını yükle (cmd /c içinde vcvars64.bat)
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64" -DSAR_BUILD_TESTS=ON -DSAR_BUILD_GCS=ON'

# 2. YKİ ve tüm testleri derle
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && cmake --build build --target sar_protocol sar_protocol_tests SarGcs gcs_core_tests'

# 3. Headless birim + UI testlerini çalıştır (QT_QPA_PLATFORM=offscreen ile penceresiz)
cmd /c 'set QT_QPA_PLATFORM=offscreen && ctest --test-dir build --output-on-failure'

# 4. Canlı simülasyon testi (ayrı terminalde mock ArduCopter + SarGcs.exe)
python sim\mock_arducopter.py --transport udp --port 14550
.\build\gcs_cpp\SarGcs.exe
```

*(Not: `SarGcs.exe` doğrudan çalıştırılırken `C:\Qt\6.8.3\msvc2022_64\bin` `PATH` içinde olmalı veya `windeployqt6` ile DLL'ler kopyalanmalıdır.)*

---

## 4. Project Structure

```text
<REPO_ROOT>\
├── CMakeLists.txt                                  # -DSAR_BUILD_GCS=ON seçeneği ve mavlink FetchContent
├── gcs_cpp/
│   ├── CMakeLists.txt                              # gcs_core (STATİK lib), SarGcs (WIN32/console exe), gcs_core_tests
│   ├── main.cpp                                    # QApplication, theme yükleme, MainWindow
│   ├── core/
│   │   ├── comms/
│   │   │   ├── transport.hpp                       # IMavlinkTransport, TransportType, TransportConfig
│   │   │   ├── udp_transport.hpp/.cpp              # Auto-peer learning UDP (:14550)
│   │   │   ├── serial_transport.hpp/.cpp           # Qt6::SerialPort Micro-USB / UART-USB / SiK
│   │   │   └── tcp_transport.hpp/.cpp              # TCP istemci (:5760 SITL / Wi-Fi TCP)
│   │   ├── mavlink/
│   │   │   ├── vehicle_state.hpp                   # ArduCopterMode, GpsFixType, LinkState, VehicleState, StatusLogEntry
│   │   │   ├── mavlink_session.hpp/.cpp            # MAVLink v2 codec, heartbeat watchdog, stream rates, ARM/MODE/RTL/LAND/GUIDED
│   │   │   ├── parameter_manager.hpp/.cpp          # PARAM_REQUEST_LIST/SET, eksik indeks yeniden istemi, .param import/export
│   │   │   └── mission_manager.hpp/.cpp            # MISSION_ITEM_INT yükleme/indirme/silme + FENCE senkronizasyonu
│   │   ├── map/
│   │   │   └── tile_cache.hpp/.cpp                 # Web Mercator karo matematiği, SQLite cache, Strict Offline kilidi, async indirici
│   │   └── storage/
│   │       └── session_database.hpp/.cpp           # QSQLITE WAL uçuş kaydı (5 Hz toplu yazım) + CSV dışa aktarım
│   ├── ui/
│   │   ├── theme.hpp/.cpp                          # Taktik koyu kokpit QSS ve semantik renk tokenları
│   │   ├── main_window.hpp/.cpp                    # QMainWindow, bağlantı araç çubuğu, QDockWidget yerleşimi, eklenti kancaları
│   │   ├── pfd_hud_widget.hpp/.cpp                 # Özel QPainter Yapay Ufuk (roll/pitch/yaw/alt/speed/mode/failsafe)
│   │   ├── telemetry_panel.hpp/.cpp                # Düzenli sayısal telemetri kartları (GPS/Batarya/İrtifa/Hız/Link)
│   │   ├── offline_map_widget.hpp/.cpp             # Saf C++ QPainter Slippy-Tile Harita + Rota + Geofence + Mission + IMapOverlay
│   │   ├── tile_prefetch_dialog.hpp/.cpp           # Uçuş öncesi alan karo indirici penceresi
│   │   ├── mission_panel.hpp/.cpp                  # Waypoint tablosu + Yükle/İndir/Temizle + Geofence (MaxAlt/MaxRadius)
│   │   ├── parameter_panel.hpp/.cpp                # Arama/filtreleme/düzenleme/.param dosya aktarımı
│   │   └── mavlink_console_widget.hpp/.cpp         # STATUSTEXT önem dereceli günlük + canlı MAVLink mesaj Hz tablosu
│   └── tests/
│       ├── test_mavlink_session.cpp
│       ├── test_parameter_manager.cpp
│       ├── test_mission_manager.cpp
│       ├── test_tile_cache.cpp
│       ├── test_session_database.cpp
│       └── test_ui_widgets.cpp
└── sim/
    └── mock_arducopter.py                          # Gerçek MAVLink v2 UDP/TCP ArduCopter simülatörü
```

---

## 5. Çekirdek Alt-Sistem ve Arayüz Sözleşmeleri

### 5.1. Taşıyıcı Katmanı (`IMavlinkTransport`)

Tüm taşıyıcılar tek soyut `QObject` arayüzü arkasında çalışır; böylece `MavlinkSession` UDP, Micro-USB Serial veya TCP olduğunu bilmez:

```cpp
enum class TransportType { Udp, Serial, Tcp };

struct TransportConfig {
    TransportType type{TransportType::Udp};
    QString host{"0.0.0.0"};         // UDP bind adresi veya TCP/UDP hedef IP
    quint16 local_port{14550};       // UDP dinleme portu
    quint16 remote_port{14550};      // TCP port (5760) veya sabit UDP hedef portu
    QString serial_port_name;        // örn. "COM4" (Micro-USB Pixhawk)
    qint32 baud_rate{115200};        // 57600, 115200, 230400, 500000, 921600
};
```

- **Arayüz Metotları**: `open(const TransportConfig&)`, `close()`, `sendBytes(const QByteArray&)`, `isOpen() const`.
- **Sinyaller**: `bytesReceived(QByteArray)`, `connectionStateChanged(bool connected, QString detail)`, `errorOccurred(QString)`.
- **UDP Eş Öğrenme (Auto-Peer Learning)**: `0.0.0.0:14550` dinlenirken Pi 5 veya SITL'den gelen ilk geçerli datagramın kaynak IP:port adresi öğrenilir ve giden tüm MAVLink komutları (`HEARTBEAT`, `ARM`, `RTL`, `MISSION`, `PARAM`) bu adrese yanıt olarak gönderilir (statik hedef girilmişse doğrudan oraya gider).
- **Serial (Micro-USB) Esnekliği**: `SerialTransport::availablePorts()` ile port açıklaması + VID/PID bilgisi listelenir (`Pixhawk / Cube / FTDI / CP210x` kolay tanınır). Donanım yoksa boş liste döner, uygulama asla çökmez.

---

### 5.2. MAVLink Oturumu & ArduCopter Komutları (`MavlinkSession`)

- **Sistem/Bileşen Kimliği**: YKİ varsayılan `sysid = 255`, `compid = MAV_COMP_ID_MISSIONPLANNER (190)`. Her `1000 ms`'de `HEARTBEAT (MAV_TYPE_GCS)` gönderir.
- **Bağlantı Sağlık Durumu (`LinkState`)**:
  - `Disconnected`: Kullanıcı bağlantıyı açmadı / kapattı.
  - `Connecting`: Taşıyıcı açık, henüz geçerli İHA `HEARTBEAT` (`autopilot != MAV_AUTOPILOT_INVALID`) gelmedi.
  - `Connected`: Son 3.0 saniye içinde İHA `HEARTBEAT` alındı.
  - `LinkLost`: Bağlıydı ancak `> 3000 ms` süredir İHA `HEARTBEAT` gelmedi (kırmızı alarm + PFD üzerinde büyük `LINK LOST` uyarısı).
- **Otomatik Veri Akışı İstemi (Stream Request)**: İlk İHA `HEARTBEAT` geldiğinde ArduCopter'a hem `MAV_CMD_SET_MESSAGE_INTERVAL` hem de uyumluluk için `REQUEST_DATA_STREAM` ile akış hızları istenir:
  - `ATTITUDE` (10 Hz), `GLOBAL_POSITION_INT` (5 Hz), `VFR_HUD` (5 Hz), `SYS_STATUS` (2 Hz), `GPS_RAW_INT` (2 Hz), `RC_CHANNELS` (2 Hz).
- **Paket Kayıp Oranı & Mesaj Frekansı**: MAVLink paket `seq` farklarından kayıp yüzdesi (`packet_loss_pct`) ve son 1 saniyedeki mesaj tipi başına Hz (`msg_rates_hz`) hesaplanır.
- **ArduCopter Uçuş Modları (Custom Mode Mapping)**:
  - `0: STABILIZE`, `2: ALT_HOLD`, `3: AUTO`, `4: GUIDED`, `5: LOITER`, `6: RTL`, `9: LAND`, `16: POSHOLD` (bilinmeyen kodlarda `MODE_<num>` güvenli gösterim).
- **Güvenlik Onaylı Komutlar**:
  - `setFlightMode(ArduCopterMode)` (`MAV_CMD_DO_SET_MODE` + `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`)
  - `armDisarm(bool arm, bool force = false)` (`MAV_CMD_COMPONENT_ARM_DISARM`, `param2 = 21196` sadece Force ARM onaylıysa)
  - `setHomeToCurrent()` (`MAV_CMD_DO_SET_HOME`)
  - `guidedGoTo(double lat, double lon, float rel_alt_m)` (`SET_POSITION_TARGET_GLOBAL_INT`)
  - Her komut `COMMAND_ACK` ile izlenir (`2000 ms` timeout, en fazla 2 yeniden deneme); `ARM`, `DISARM`, `Force ARM`, `RTL` ve `LAND` arayüzde çift onay / uyarı diyaloğu arkasındadır.

---

### 5.3. Parametre Yöneticisi (`ParameterManager`)

- `requestAllParameters()`: `PARAM_REQUEST_LIST` yollar; gelen `PARAM_VALUE` paketlerini `param_index` üzerinden tabloya işler ve `progressChanged(received, total)` sinyali yayar.
- **Eksik İndeks Kurtarma**: Son paketten `800 ms` sonra hâlâ eksik indeksler varsa (`< param_count`) yalnızca eksik indeksler için `PARAM_REQUEST_READ` (en fazla 3 tur) yollar.
- `setParameter(QString name, float value, MAV_PARAM_TYPE type)`: `PARAM_SET` yollar, geri dönen `PARAM_VALUE` ile doğrulayıp `parameterUpdated` veya `parameterWriteFailed` sinyali yayar.
- **Mission Planner Uyumlu `.param` Dosya Aktarımı**: `NAME,VALUE` (ve `#` yorum satırı) biçiminde dışa/içe aktarım; içe aktarımda mevcut parametrelerle fark (diff) özeti gösterip onay ister.

---

### 5.4. Görev & Geofence Yöneticisi (`MissionManager`)

- **MAVLink Mission Protocol (INT)**: `MISSION_COUNT` → `MISSION_REQUEST_INT` → `MISSION_ITEM_INT` (`lat/lon * 1e7`) → `MISSION_ACK` sıralı durum makinesi (upload, download ve clear için `1500 ms` adım zaman aşımı ve 3 yeniden deneme).
- **Desteklenen Görev Öğeleri**: `NAV_WAYPOINT (16)`, `NAV_LOITER_UNLIM (17)`, `NAV_RETURN_TO_LAUNCH (20)`, `NAV_LAND (21)`, `NAV_TAKEOFF (22)`.
- **Geofence Yönetimi**: ArduCopter parametreleri üzerinden (`FENCE_ENABLE`, `FENCE_TYPE`, `FENCE_ALT_MAX`, `FENCE_RADIUS`, `FENCE_ACTION`) okuma/yazma + harita üzerinde `Home` merkezli yarıçap çemberi çizimi.

---

### 5.5. Saf C++ Offline Harita & Genişletme Arayüzü (`TileCache`, `OfflineMapWidget`)

- **Varsayılan Başlangıç Merkezi & Zoom**: **Varsayılan Merkez (İstanbul / Pendik)** (`lat = 40.905125`, `lon = 29.277744`, varsayılan zoom `16`).
- **Web Mercator Slippy-Tile Matematiği (`EPSG:3857`)**:
  - Zoom aralığı: `z ∈ [2, 19]`, karo boyutu `256×256 px`, enlem sınırı `[-85.05112878, +85.05112878]`.
- **SQLite Karo Önbelleği (`data/map_tiles/tiles.sqlite`)**:
  - Tablo: `tiles(provider TEXT, z INTEGER, x INTEGER, y INTEGER, fetched_at INTEGER, image BLOB, PRIMARY KEY(provider, z, x, y))`.
  - RAM içinde LRU `QCache<TileKey, QPixmap>` (`256` karo ≈ ~64 MB tavanı).
- **Katı Çevrimdışı Anahtarı (`setStrictOffline(bool)`)**:
  - `true` iken yalnızca disk/SQLite önbelleğinden okur, **sıfır ağ isteği** atar; önbellekte olmayan karolarda temiz koyu ızgara placeholder (`"Önbellekte yok"`) çizer.
- **Desteklenen Sağlayıcılar (Tek Tıkla Canlı Geçiş + `QSettings` Kaydı)**:
  1. `Esri Uydu` (`https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}`) — Varsayılan
  2. `OpenStreetMap` (`https://tile.openstreetmap.org/{z}/{x}/{y}.png`)
  3. `OpenTopoMap` (`https://tile.opentopomap.org/{z}/{x}/{y}.png`)
  *(Harita sol üstündeki katman seçicisinden tek tıkla canlı geçiş yapılır ve son seçili katman `QSettings` ile saklanır. Tüm HTTP isteklerinde özel `User-Agent: SarGcs/1.0` başlığı ve eşzamanlı istek sınırı `<= 4` uygulanır.)*
- **Alan Önbellekleme (`TilePrefetchDialog`)**: Haritadaki görünür alan (veya seçili merkez + km yarıçap) için seçili zoom aralıklarındaki karoları önceden hesaplayıp ilerleme çubuğuyla `tiles.sqlite`'a indirir.
- **Eklenti Kancası (`IMapOverlay`)**:
  ```cpp
  class IMapOverlay {
  public:
      virtual ~IMapOverlay() = default;
      virtual void paint(QPainter& painter, const MapProjection& proj) = 0;
      virtual bool handleClick(const QPointF& screen_pos, const sar::geo::GeoPoint& geo_pos) = 0;
  };
  ```
  `OfflineMapWidget::addOverlay(IMapOverlay*)` sayesinde sıradaki `gcs-sar-pins` modülü tespit pinlerini doğrudan haritaya çizebilir.

---

### 5.6. Oturum Kaydı ve CSV Dışa Aktarım (`SessionDatabase`)

- **Dosya & Mod**: `data/sessions/sar_gcs_sessions.sqlite` (`QSQLITE`, `PRAGMA journal_mode=WAL; PRAGMA synchronous=NORMAL; PRAGMA foreign_keys=ON;`).
- **Tablo Şeması (DDL)**:
  ```sql
  CREATE TABLE IF NOT EXISTS schema_version (
      version INTEGER PRIMARY KEY
  );
  CREATE TABLE IF NOT EXISTS sessions (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      started_at_ms INTEGER NOT NULL,
      ended_at_ms INTEGER,
      transport_desc TEXT NOT NULL,
      notes TEXT DEFAULT ''
  );
  CREATE TABLE IF NOT EXISTS telemetry_samples (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      session_id INTEGER NOT NULL REFERENCES sessions(id) ON DELETE CASCADE,
      ts_ms INTEGER NOT NULL,
      lat REAL NOT NULL,
      lon REAL NOT NULL,
      rel_alt_m REAL NOT NULL,
      amsl_alt_m REAL NOT NULL,
      roll_deg REAL NOT NULL,
      pitch_deg REAL NOT NULL,
      yaw_deg REAL NOT NULL,
      groundspeed_mps REAL NOT NULL,
      climbrate_mps REAL NOT NULL,
      battery_v REAL NOT NULL,
      battery_pct INTEGER NOT NULL,
      gps_fix INTEGER NOT NULL,
      sats INTEGER NOT NULL,
      hdop REAL NOT NULL,
      flight_mode TEXT NOT NULL,
      armed INTEGER NOT NULL
  );
  CREATE TABLE IF NOT EXISTS statustext_logs (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      session_id INTEGER NOT NULL REFERENCES sessions(id) ON DELETE CASCADE,
      ts_ms INTEGER NOT NULL,
      severity INTEGER NOT NULL,
      text TEXT NOT NULL
  );
  ```
- **Performans Kuralı**: Telemetri örnekleri bellekte tamponlanıp `200 ms` (5 Hz) aralıklarla tek bir `BEGIN IMMEDIATE ... COMMIT` işlemi içinde diske yazılır; UI thread asla kare başına senkron disk I/O'su ile kilitlenmez.
- **CSV Dışa Aktarım**: Seçili `session_id` tüm telemetri sütunlarıyla RFC-4180 uyumlu `.csv` dosyasına aktarılır.

---

### 5.7. Arayüz Tasarım Sözleşmesi (`frontend-ui-engineering`)

- **Görünüm Sistemi (Monokrom Akademik Mühendislik Enstrümantasyonu)**:
  - Ana tuval `#0E0E0E` (mat siyah), panel yüzeyi `#161616` (nötr koyu gri), ince teknik kenarlık `#2E2E2E`, ana metin `#F0F0F0`, ikincil metin `#8A8A8A`.
  - Keskin mühendislik geometrisi: ince `1 px` ızgara çizgileri, `0–2 px` köşe yarıçapı, tablosal monospace telemetri sayıları (`Cascadia Mono`/`Consolas`), ters beyaz birincil eylem düğmeleri (`#EAEAEA` / `#0E0E0E`) ve gradyansız düz yüzeyler.
  - Güvenlik kısıtlı semantik vurgu: yalnızca kritik uçuş güvenliği durumları için mat koyu kırmızı (`#C44545`: `ARMED`, `BAĞLANTI KOPTU (LINK LOST)`, `[CRIT]`, `Force ARM` / `LAND` sol kenar çubuğu); geri kalan tüm rozet ve harita/PFD çizgileri yüksek kontrastlı siyah-beyaz-gri monokrom hiyerarşidedir (`#E6E6E6` / `#B0B0B0` / `#D9D9D9`).
  - **Erişilebilirlik & Güvenlik Kuralı**: Durumlar **asla yalnızca renkle** gösterilmez; her rozet renk + açık metin taşır (`ARMED` / `DISARMED`, `3D FIX (12)` / `NO GPS`, `BAĞLI` / `KOPTU`).
  - **Hibrit Arayüz Dili**: Tüm menüler, dock başlıkları, etiketler, diyaloglar ve uyarılar **Türkçe** (`Uçuş Verisi`, `Görev Planı`, `Parametreler`, `Konsol`, `Bağlan`, `Harita Alanı İndir`) olur; uluslararası ArduCopter uçuş modları ve havacılık kısaltmaları (`ARM`, `DISARM`, `RTL`, `LOITER`, `ALT_HOLD`, `STABILIZE`, `GUIDED`, `AUTO`, `LAND`, `HDOP`, `AGL`, `AMSL`, `EKF`) standart **İngilizce** kalır.
- **Ana Pencere Yerleşimi (`MainWindow`, `1280×720` minimum responsive, `QDockWidget` + `QSettings`)**:
  - **Üst Bağlantı Çubuğu**: Taşıyıcı seçici (`UDP` / `Serial (Micro-USB)` / `TCP`), adres/COM port + baud seçici, `Bağlan/Kes` düğmesi, canlı `LinkState` rozeti, `Offline Mod` anahtarı ve `Harita Alanı İndir` düğmesi.
  - **Merkez (`CentralWidget`)**: `OfflineMapWidget` (sol üstünde hızlı harita katmanı + "İHA'yı Ortala" + mesafe ölçeği).
  - **Sol Dock**: `PfdHudWidget` (üstte yapay ufuk + mod/armed banner) + `TelemetryPanel` (altta düzenli sayısal kartlar + hızlı mod/ARM/RTL komut çubuğu).
  - **Alt Dock (Sekmeli `QTabWidget`)**: `Görev Planı` (`MissionPanel`), `Parametreler` (`ParameterPanel`), `MAVLink Konsol` (`MavlinkConsoleWidget`).
  - **Sağ Dock Yuvası**: V1 çekirdekte opsiyonel kapalı/boş yuva (`gcs-sar-pins` ve `gcs-vlm-engine` modülleri doğrudan buraya yerleşecek).
- **Hata ve Boş Durumlar**: Bağlantı yokken PFD/Telemetri temiz `BEKLENİYOR / BAĞLI DEĞİL` durumunu gösterir; görev/parametre listesi boşken açık yönlendirme metni ve yenileme düğmesi sunar.

---

## 6. Code Style (C++20 + Qt 6)

- **Dosyalar**: `snake_case.hpp` / `snake_case.cpp`
- **Sınıflar**: `PascalCase` (`MavlinkSession`, `OfflineMapWidget`)
- **Metot/Slot/Sinyaller**: `camelCase` (`telemetryUpdated`, `onBytesReceived`, `setStrictOffline`)
- **Mülkiyet & Güvenlik**: Qt ebeveyn-çocuk ağacı veya `std::unique_ptr`; tüm `QObject` bağlantılarında modern fonksiyon işaretçisi sözdizimi (`connect(src, &Src::sig, dst, &Dst::slot)`).
- **Örnek İmza Deseni**:

```cpp
namespace sar::gcs {

class MavlinkSession final : public QObject {
    Q_OBJECT
public:
    explicit MavlinkSession(QObject* parent = nullptr);

    void attachTransport(IMavlinkTransport* transport);
    void requestArmDisarm(bool arm, bool force = false);

signals:
    void vehicleStateChanged(const VehicleState& state);
    void linkStateChanged(LinkState state);
    void commandAckReceived(quint16 command_id, quint8 result);
};

} // namespace sar::gcs
```

---

## 7. Testing Strategy (GoogleTest + QtTest + Simülatör)

Tüm otomatik testler `QT_QPA_PLATFORM=offscreen` ortamında headless ve ağsız çalışır:
1. **`test_mavlink_session.cpp`**:
   - Ham MAVLink v2 `HEARTBEAT`, `ATTITUDE`, `GLOBAL_POSITION_INT`, `VFR_HUD`, `GPS_RAW_INT`, `SYS_STATUS`, `STATUSTEXT` bayt akışı ayrıştırma ve `VehicleState` güncelleme.
   - `setFlightMode(Rtl)`, `requestArmDisarm(true)` paketlerinin `mavlink_msg_command_long_decode` ile doğrulanması ve `COMMAND_ACK` işlemesi.
   - Heartbeat watchdog (`> 3000 ms` sessizlikte `LinkLost` geçişi) ve `seq` atlamasından paket kayıp yüzdesi hesabı.
2. **`test_parameter_manager.cpp`**:
   - Tam parametre listesi alımı, eksik indeks tespiti sonrası otomatik `PARAM_REQUEST_READ` yeniden istemi, `setParameter` doğrulama ve `.param` dosya kaydet/yükle/diff testi.
3. **`test_mission_manager.cpp`**:
   - 3 waypoint'lik görev yükleme (`MISSION_COUNT` → `MISSION_REQUEST_INT` → `MISSION_ITEM_INT` → `MISSION_ACK`) ve geri indirme round-trip testi.
4. **`test_tile_cache.cpp`**:
   - Bilinen **Varsayılan Merkez (`40.905125, 29.277744`, `z=16`)** koordinatının Slippy-Tile `(x, y)` ileri/ters dönüşüm doğruluğu.
   - SQLite `tiles.sqlite` yazma/okuma ve `strict_offline = true` iken eksik karo için ağ çağrısı yapmadan `std::nullopt` dönüşü.
5. **`test_session_database.cpp`**:
   - SQLite WAL oturumu açma, toplu telemetri + `STATUSTEXT` yazma, oturum kapatma ve RFC-4180 CSV dışa aktarım doğrulaması.
6. **`test_ui_widgets.cpp`** (`Qt6::Test`, `QTEST_MAIN` veya GTest + `QApplication`):
   - `PfdHudWidget` (farklı roll/pitch/armed/link-lost durumlarında render hatasızlığı).
   - `OfflineMapWidget` (İHA izi, geofence, waypoint ve özel `IMapOverlay::paint` / `handleClick` çağrısı).
   - `MainWindow` oluşturma, `1280×720` boyuta sığma ve taşıyıcı değiştirme (UDP / Serial / TCP) smoke testi.
7. **Canlı Uçtan Uca Simülasyon (`sim/mock_arducopter.py`)**:
   - Python ile UDP (`127.0.0.1:14550`) ve TCP (`127.0.0.1:5760`) üzerinden çalışan sahte ArduCopter ile gerçek `SarGcs.exe` bağlantısı, PFD hareketi, harita uçuş izi, `ARM`/`LOITER`/`RTL` ve `Mission` yükleme testi.

---

## 8. Boundaries

- **Always (Her Zaman Yap)**:
  - `common/` (`sar_protocol`) içine Qt bağımlılığı sokma; coğrafi tiplerde `sar::geo::GeoPoint` yeniden kullan.
  - MAVLink `c_library_v2` başlıklarını `SYSTEM` olarak bağla (`/W4` sıfır uyarı).
  - SQLite yazımlarını toplu işlem (`transaction`) içinde yap; GUI thread'ini dondurma.
  - `ARM`, `DISARM`, `Force ARM`, `RTL`, `LAND` komutlarını onay kilidi arkasında tut.
- **Ask First (Önce Sor)**:
  - `Widgets/Network/SerialPort/Sql/Test` dışında yeni Qt modülü eklemek.
  - `SessionDatabase` şemasını V1'den sonra geriye dönük uyumsuz değiştirmek.
  - Yeni üçüncü parti GUI veya harita kütüphanesi eklemek.
- **Never (Asla Yapma)**:
  - `QtWebEngine` veya gömülü tarayıcı eklemek.
  - GUI thread'inde bloklayıcı `waitForReadyRead` / senkron HTTP indirmesi çalıştırmak.
  - Onaysız tek tıkla `ARM`/`DISARM` göndermek.

---

## 9. Success Criteria (Bitiş Koşulları)

1. `SarGcs.exe` ve `gcs_core_tests.exe` Windows MSVC 2022 x64 (`/W4`) altında **sıfır hata ve sıfır uyarıyla** derlenir.
2. `common` (32 test) + `gcs_core_tests` (`QT_QPA_PLATFORM=offscreen`) altındaki tüm testlerin **%100'ü** `ctest` içinde hatasız geçer.
3. `SarGcs.exe`, `sim/mock_arducopter.py` ile hem **UDP (`:14550`)** hem **TCP (`:5760`)** üzerinden bağlanır; canlı yapay ufuk, harita üzerinde hareketli İHA/rota, görev yükleme, parametre listeleme ve SQLite/CSV kayıt çalışır; fiziksel Pixhawk yokken `Serial (Micro-USB)` COM listelemesi hatasız yönetilir.

---

## 10. Out of Scope (Sonraki Modüllere Bırakılanlar)

- SAR TCP `:14560` sunucusu, Pi 5 sağlık paneli, tespit pinleri, Pin Pop-up ve CSV deney değerlendiricisi → **`gcs-sar-pins`** (sıradaki modül).
- Yerel Gemma 4 E4B `llama-server.exe` gömülü yöneticisi → **`gcs-vlm-engine`**.
- Pixhawk firmware yükleme, 6-eksen ivmeölçer/pusula kalibrasyon sihirbazı, canlı video akışı → **V2 Backlog**.

---

## 11. Resolved Decisions (Çözümlenmiş Tasarım Kararları)

1. **Varsayılan Harita Başlangıç Konumu ve Katmanı**: Harita açılışta **Varsayılan Merkez (`40.905125, 29.277744`, zoom `16`)** merkezli ve **Esri Uydu** katmanıyla başlar; harita üzerinden **Esri Uydu / OpenStreetMap / OpenTopoMap** arasında tek tıkla canlı geçiş yapılır ve tercih `QSettings` içinde korunur.
2. **Hibrit Arayüz Dili**: Tüm menüler, paneller, diyaloglar ve uyarılar **Türkçe** olurken uluslararası ArduCopter modları ve havacılık kısaltmaları (`ARM`, `DISARM`, `RTL`, `LOITER`, `ALT_HOLD`, `HDOP`, `AGL`, `AMSL`, `EKF`) standart **İngilizce** kalır.
