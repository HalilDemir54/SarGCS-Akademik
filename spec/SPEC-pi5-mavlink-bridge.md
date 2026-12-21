# Spec: pi5-mavlink-bridge — V1

- **Module ID**: `pi5-mavlink-bridge`
- **Status**: `approved`
- **Depends on**: — *(kök bağımlılığı döngüsüz; ortak `sar::geo::VehiclePose` / `sar::Result<T>` tipleri için `common/` [`sar::protocol`] ve `mavlink::ardupilotmega` bağlanır)*
- **Consumers**: `pi5-vision-sync`, `gcs-core` (dolaylı olarak MAVLink v2 UDP `:14550` akışı)
- **Capability Map**: [capability-map.md](./capability-map.md)

---

## Varsayımlar (Assumptions Surfaced)

1. **%100 Qt-Bağımsız C++20 & Çift Platform Derleme**: Raspberry Pi 5 üzerinde headless çalıştığı için `pi5-mavlink-bridge` sıfır Qt ve sıfır OpenCV bağımlılığı ile saf **C++20 STL + POSIX (`termios`/`poll`/BSD socket)** üzerinde derlenecektir (`-DSAR_BUILD_GCS=OFF -DSAR_BUILD_PI5_BRIDGE=ON`). Aynı kod tabanı Windows'ta (`Win32 COM + Winsock2 WSAPoll`) MSVC 2022 x64 `/W4` ile de derlenerek `sim/mock_arducopter.py` ve `SarGcs.exe` ile uçtan uca geliştirici bilgisayarında test edilebilecektir.
2. **Esnek Pixhawk Giriş Kaynağı (`--fc-uri`)**: Sahada birincil yol `TELEM2` UART (`serial:///dev/ttyAMA0:921600`), masaüstü/yedek yol doğrudan Micro-USB (`serial:///dev/ttyACM0:115200` / `serial:///dev/ttyUSB0:115200` veya `serial://auto:115200`), kablosuz/SITL test yolu ise `udp://...` ve `tcp://127.0.0.1:5760` olacaktır. Bağlantı kopmasında köprü kapanmaz; `500 ms` → `5000 ms` üstel geri çekilmeli yeniden bağlanma uygular.
3. **Donanım Güç Koruması (TELEM2)**: Pixhawk `TELEM2` ↔ Pi 5 GPIO UART bağlantısında **yalnızca `TX`, `RX`, `GND` bağlanır; `5V` pini kesinlikle bağlanmaz** (Pi 5 kendi 5V/5A UBEC beslemesini kullanır).
4. **Aşağı Akış Yönlendirme & Güvenlik Varsayılanı**: Köprü gelen MAVLink v2 çerçevelerini tam paket sınırında iki ana hedefe çoğaltır:
   - **Yer Kontrol İstasyonu (`gcs`)**: Varsayılan UDP `<GCS_IP>:14550` (veya auto-peer öğrenmeli UDP) ile **tam çift yönlü** (`ARM`/`RTL`/`MODE`/`PARAM`/`MISSION` komutlarını Pixhawk'a iletir).
   - **Yerel Python Vision (`vision`)**: Varsayılan UDP `127.0.0.1:14540`; **varsayılan olarak salt-okunur (`vision_read_only = true`)** yapılandırılır ki görüntü servisindeki olası bir hata Pixhawk'a uçuş komutu göndermesin (istenirse `--vision-writable` / JSON yapılandırmasıyla açılabilir).
5. **Companion Kimliği & YKİ Uyumluluğu**: Köprü 1 Hz `HEARTBEAT(MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID)` yayınını `sysid = 42`, `compid = 191` (`MAV_COMP_ID_ONBOARD_COMPUTER`) ile gönderir. `gcs-core` `MavlinkSession` bunları araç dışı heartbeat olarak filtrelediği için YKİ'nin Pixhawk (`sysid = 1`) kilidi ve 3 sn watchdog'u bozulmaz.
6. **Zaman Eşlemeli Poz Sorgusu (`TelemetryBuffer` + UDP JSON RPC `:14542`)**: `pi5-vision-sync` görüntü yakaladığı andaki (`steady_clock` ms) İHA pozunu alabilmek için hem `:14540` ham MAVLink UDP akışını dinleyebilir hem de köprünün `127.0.0.1:14542` yerel UDP JSON uç noktasından `pose_at` sorgusuyla **en kısa yay yaw enterpolasyonlu** `sar::geo::VehiclePose` + köprü `health` istatistiklerini (`rx_hz`, `packet_loss_pct`, `mavlink_ok`, `vehicle_sysid`) çekebilir.

→ *Bu varsayımlardan değiştirmek istediğiniz varsa (ör. `vision` uç noktasının varsayılan okuma/yazma izni veya RPC portu `14542`) lütfen onay öncesi belirtin.*

---

## 1. Objective (Amaç ve Başarı İlişkisi)

Pixhawk 2.4.8 (ArduCopter) ile Raspberry Pi 5 üzerindeki Python YOLO11 servisi ve Windows C++ Yer Kontrol İstasyonu arasında **deterministik, düşük gecikmeli, çift yönlü ve taşıyıcıdan bağımsız MAVLink v2 yönlendiricisi (`sar_mav_bridge`)** sağlamak.

Doğrudan hizmet ettiği **Saha KPI Hedefleri**:
- **Pi 5 Çıkarım Hızı ≥ 15 FPS**: Seri port okuma, MAVLink ayrıştırma, heartbeat ve telemetri enterpolasyonunu Python GIL dışındaki hafif bir C++20 sürecinde izole eder.
- **Konumlandırma Hatası ≤ 10 m**: Yakalama anı monotonik zaman damgasına (`ts_mono_ms`) göre `GLOBAL_POSITION_INT` + `ATTITUDE` enterpolasyonu (`TelemetryBuffer`) sunarak 20 Hz'lik uçuş hareketi kaynaklı gecikme sapmasını (`~5–10 m/s` hızda her `100 ms` `~1 m` hata) azaltır.
- **Tespitten Pine Gecikme ≤ 5 sn & Wi-Fi ≥ 100 m**: Yalnızca tam ve CRC doğrulamalı MAVLink v2 çerçevelerini UDP datagram sınırında göndererek parçalı/bozuk paket kaynaklı tekrar ve beklemeleri önler.

---

## 2. Tech Stack

- **Dil & Standart**: C++20 (`std::chrono::steady_clock`, `std::span`, `std::string_view`, `std::vector`, `std::deque`, RAII dosya tanımlayıcıları)
- **Derleyiciler**:
  - Raspberry Pi 5 (Raspberry Pi OS 64-bit): GCC 12+ (`-Wall -Wextra -Wpedantic -Werror=return-type`)
  - Windows (geliştirme & simülatör testi): MSVC 2022 x64 (`/W4 /utf-8 /permissive-`, `NOMINMAX`, `WIN32_LEAN_AND_MEAN`, `ws2_32.lib`)
- **Derleme Sistemi**: CMake `>= 3.24` + Ninja (`CMakePresets.json` içinde `linux-pi5`, `windows-x64-debug`, `windows-x64-release` ile uyumlu)
- **Bağımlılıklar**:
  - `sar::protocol` (`common/` — `sar::geo::VehiclePose`, `sar::Result<T>`)
  - `mavlink::ardupilotmega` (`mavlink/c_library_v2`, commit `d64fc6de53da2ac20b7c747a54bf656803aaa9a4`, `SYSTEM` include + `mavlink_headers.hpp` içinde `/W4` uyarı izolasyonu)
  - `nlohmann/json` (`v3.11.3` — yapılandırma dosyası ve yerel `:14542` JSON RPC)
  - `googletest` (`v1.15.2` — yalnızca `SAR_BUILD_TESTS=ON` iken birim ve entegrasyon testleri)

---

## 3. Commands (Derleme, Test ve Çalıştırma)

### Raspberry Pi 5 (64-bit Linux — Headless, Qt Yok)
```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DSAR_BUILD_GCS=OFF -DSAR_BUILD_PI5_BRIDGE=ON -DSAR_BUILD_TESTS=ON
cmake --build build --target sar_protocol sar_protocol_tests sar_mav_bridge sar_mav_bridge_tests
ctest --test-dir build --output-on-failure

# Örnek saha çalıştırma (Pixhawk TELEM2 UART -> Pi 5 Vision + YKİ Wi-Fi UDP)
./build/companion_pi5/mavlink_bridge/sar_mav_bridge \
  --fc-uri serial:///dev/ttyAMA0:921600 \
  --gcs udp://192.168.1.50:14550 \
  --vision udp://127.0.0.1:14540 \
  --rpc-port 14542
```

### Windows (MSVC 2022 x64 — Simülatör / SITL ile Doğrulama)
```bat
:: 1. Yapılandır & Derle
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64" -DSAR_BUILD_TESTS=ON -DSAR_BUILD_GCS=ON -DSAR_BUILD_PI5_BRIDGE=ON && cmake --build build --target sar_mav_bridge sar_mav_bridge_tests sar_protocol_tests gcs_core_tests'

:: 2. Tüm testler
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && set "PATH=C:\Qt\6.8.3\msvc2022_64\bin;%PATH%" && set "QT_QPA_PLATFORM=offscreen" && ctest --test-dir build --output-on-failure'

:: 3. Canlı uçtan uca yerel test (sim/mock_arducopter.py -> sar_mav_bridge -> SarGcs.exe)
python sim\mock_arducopter.py --transport tcp --port 5760
build\companion_pi5\mavlink_bridge\sar_mav_bridge.exe --fc-uri tcp://127.0.0.1:5760 --gcs udp://127.0.0.1:14550 --vision udp://127.0.0.1:14540 --rpc-port 14542
```

---

## 4. Project Structure

```text
<REPO_ROOT>\
├── CMakeLists.txt                                      # SAR_BUILD_PI5_BRIDGE=ON + mavlink FetchContent paylaşımı
└── companion_pi5/
    └── mavlink_bridge/
        ├── CMakeLists.txt                              # bridge_core (static lib), sar_mav_bridge (exe), sar_mav_bridge_tests
        ├── README.md                                   # Pi 5 UART/Micro-USB kablolama, udev, systemd kurulum notları
        ├── config/
        │   └── bridge.json.example                     # Varsayılan JSON yapılandırma şablonu
        ├── deploy/
        │   └── sar-mav-bridge.service                  # Raspberry Pi OS 64-bit systemd servis birimi
        ├── include/sar_bridge/
        │   ├── mavlink_headers.hpp                     # İzole ardupilotmega/mavlink.h sarmalayıcısı (/W4 temiz)
        │   ├── link_uri.hpp                            # LinkScheme, LinkEndpoint, parseLinkUri
        │   ├── link.hpp                                # IByteLink arayüzü (open/close/pollRead/writeBytes)
        │   ├── serial_link.hpp                         # POSIX termios + Win32 DCB seri port (+ auto-probe)
        │   ├── udp_link.hpp                            # İstemci / bind+auto-peer UDP bağlantısı
        │   ├── tcp_link.hpp                            # İstemci / sunucu TCP bağlantısı (SITL/Wi-Fi TCP)
        │   ├── telemetry_buffer.hpp                    # Monotonik Halka Tampon + Shortest-Arc Yaw Enterpolasyonu
        │   ├── mavlink_router.hpp                      # Çerçeve sınırında yönlendirici, watchdog, companion HB, istatistik
        │   ├── rpc_server.hpp                          # Yerel UDP :14542 JSON RPC (pose_at, health)
        │   └── bridge_config.hpp                       # CLI & JSON yapılandırma yükleyici
        ├── src/
        │   ├── link_uri.cpp
        │   ├── serial_link.cpp
        │   ├── udp_link.cpp
        │   ├── tcp_link.cpp
        │   ├── telemetry_buffer.cpp
        │   ├── mavlink_router.cpp
        │   ├── rpc_server.cpp
        │   ├── bridge_config.cpp
        │   └── main.cpp                                # Tek olay döngüsü (poll), sinyal yakalama (SIGINT/SIGTERM)
        └── tests/
            ├── test_link_uri.cpp
            ├── test_telemetry_buffer.cpp
            ├── test_mavlink_router.cpp
            ├── test_rpc_server.cpp
            └── test_loopback_links.cpp                 # Gerçek localhost UDP/TCP soket + köprü döngü testleri
```

---

## 5. Arayüzler ve Protokol Sözleşmeleri (Contract)

### 5.1. Esnek Bağlantı URI & `IByteLink` Soyutlaması (`link_uri.hpp`, `link.hpp`)

Desteklenen URI şemaları:
- `serial://<device>:<baud>` — ör. `serial:///dev/ttyAMA0:921600`, `serial:///dev/ttyACM0:115200`, `serial://auto:115200`, Windows `serial://COM4:115200` (geçersiz/sıfır baud ve boş yol reddedilir; varsayılan baud: `ttyAMA*` için `921600`, `ttyACM*`/`ttyUSB*`/`COM*` için `115200`).
- `udp://<host>:<port>` — gönderen hedef (`udp://192.168.1.50:14550` veya `udp://127.0.0.1:14540`).
- `udp-listen://<bind_ip>:<port>[?peer=ip:port]` — yerel porta bağlanır, gelen ilk geçerli MAVLink datagramından eş adresi otomatik öğrenir (`udp-listen://0.0.0.0:14551`).
- `tcp://<host>:<port>` — TCP istemci (`tcp://127.0.0.1:5760` SITL / simülatör / Wi-Fi TCP köprüsü).
- `tcp-server://<bind_ip>:<port>` — TCP sunucu (opsiyonel YKİ/debug istemci bağlantısı).

```cpp
namespace sar::bridge {

enum class LinkState : std::uint8_t {
    Disconnected = 0,
    Connecting,
    Connected,
    Error
};

class IByteLink {
public:
    virtual ~IByteLink() = default;

    [[nodiscard]] virtual bool open() = 0;
    virtual void close() = 0;
    [[nodiscard]] virtual bool isOpen() const noexcept = 0;
    [[nodiscard]] virtual LinkState state() const noexcept = 0;
    [[nodiscard]] virtual std::string description() const = 0;

    /// Non-blocking okuma: mevcut baytları buffer'a okur; okunan bayt sayısını
    /// veya kalıcı hata durumunda -1 döndürür (EAGAIN/WSAEWOULDBLOCK için 0).
    [[nodiscard]] virtual std::ptrdiff_t readSome(std::span<std::uint8_t> out,
                                                  std::string& error_out) = 0;
    [[nodiscard]] virtual bool writeAll(std::span<const std::uint8_t> data,
                                        std::string& error_out) = 0;
};

} // namespace sar::bridge
```

### 5.2. İzole Çerçeveli `MavlinkRouter` (`mavlink_router.hpp`)

- **Örnek İzolasyonu (Kritik)**: Her giriş/çıkış linki **kendi özel `mavlink_message_t` ve `mavlink_status_t`** tamponuna sahiptir (`mavlink_parse_char_buffer` ve TX tarafında `mavlink_msg_heartbeat_encode_status`); global/statik `MAVLINK_COMM_0` **asla kullanılmaz**, böylece seri porttan ve UDP'den gelen yarım bayt akışları birbirini bozmaz.
- **Paket Sınırında İletim**:
  - **Pixhawk → Aşağı Akış (`gcs`, `vision`, `extra_outs`)**: Gelen her geçerli MAVLink paketi (CRC-16/X25 + `CRC_EXTRA` doğrulanmış veya `mavlink_msg_to_send_buffer` ile tekrar serileştirilmiş tam paket) eksiksiz tek tamponda bağlı hedeflere yazılır; **yarım MAVLink paketi asla UDP üzerinden atılmaz**.
  - **YKİ (`gcs`) → Pixhawk**: YKİ'den gelen komut/parametre/görev/heartbeat çerçeveleri doğrudan Pixhawk üst bağlantısına yönlendirilir.
  - **Vision (`vision`) → Pixhawk**: `vision_read_only = true` iken `vision` soketinden gelen `COMMAND_LONG`/`PARAM_SET`/`MISSION_*` paketleri engellenir (`rejected_vision_cmds++` sayılır) veya `vision_read_only = false` iken iletilir.
- **Companion Heartbeat (`1 Hz`)**: `enable_companion_heartbeat = true` iken `sysid = 42`, `compid = 191` (`MAV_COMP_ID_ONBOARD_COMPUTER`), `MAV_TYPE_ONBOARD_CONTROLLER`, `MAV_AUTOPILOT_INVALID` gönderilir.
- **Araç Kilidi & Kayıp İstatistiği**:
  - Yalnızca `autopilot != MAV_AUTOPILOT_INVALID` ve araç `type` taşıyan (`GCS`/`ONBOARD_CONTROLLER`/`GENERIC`/`GIMBAL` hariç) heartbeat'ler `vehicle_sysid_` ve `last_vehicle_hb_ms_` günceller.
  - `msg.seq` farklarından (`(256 + seq - last_seq - 1) & 0xFF`) üst bağlantı paket kayıp yüzdesi (`packet_loss_pct`) ve mesaj/sn (`rx_hz`) hesaplanır.
- **Üst Bağlantı Yeniden Bağlanma**: Seri port koptuğunda (`EIO`/`ENXIO`/Windows `ERROR_GEN_FAILURE`) veya TCP kapandığında link kapatılır ve `backoff_ms` (`500 ms` -> `1000 ms` -> ... tavan `5000 ms`) ile otomatik tekrar denenir.

### 5.3. Monotonik `TelemetryBuffer` & Yaw Enterpolasyonu (`telemetry_buffer.hpp`)

```cpp
namespace sar::bridge {

struct TelemetrySample {
    std::int64_t ts_mono_ms{0};       // std::chrono::steady_clock
    std::uint32_t time_boot_ms{0};    // Pixhawk zaman damgası (tanı amaçlı)
    double lat_deg{0.0};
    double lon_deg{0.0};
    double rel_alt_m{0.0};            // GLOBAL_POSITION_INT.relative_alt / 1000.0
    double roll_deg{0.0};
    double pitch_deg{0.0};
    double yaw_deg{0.0};              // [0, 360)
    bool has_global_pos{false};
    bool has_attitude{false};
};

struct PoseQueryResult {
    sar::geo::VehiclePose pose{};
    std::int64_t query_ts_mono_ms{0};
    std::int64_t nearest_sample_age_ms{0};
    std::int64_t bracket_span_ms{0};  // iki komşu örnek arası (0 = tek örnek tutma/kenetleme)
    bool interpolated{false};
};

class TelemetryBuffer final {
public:
    static constexpr std::size_t kDefaultCapacity = 256;
    static constexpr std::int64_t kDefaultMaxStalenessMs = 500;

    explicit TelemetryBuffer(std::size_t capacity = kDefaultCapacity,
                             std::int64_t max_staleness_ms = kDefaultMaxStalenessMs);

    void recordGlobalPosition(std::int64_t now_mono_ms,
                              std::uint32_t time_boot_ms,
                              double lat_deg,
                              double lon_deg,
                              double rel_alt_m,
                              double hdg_deg_opt = std::numeric_limits<double>::quiet_NaN());

    void recordAttitude(std::int64_t now_mono_ms,
                        std::uint32_t time_boot_ms,
                        double roll_deg,
                        double pitch_deg,
                        double yaw_deg);

    [[nodiscard]] sar::Result<PoseQueryResult> queryPoseAt(std::int64_t ts_mono_ms) const;
    [[nodiscard]] std::size_t size() const noexcept;
};

} // namespace sar::bridge
```

- **En Kısa Yay Yaw Enterpolasyonu**: `355°` ↔ `5°` geçişinde ortalama `180°` değil **`0°`** hesaplanmalıdır (`delta = wrap180(yaw1 - yaw0); yaw = wrap360(yaw0 + alpha * delta)`).
- **Bayatlık Koruması**: Tampon boşsa veya sorgulanan zamana en yakın geçerli poz örneği `max_staleness_ms` (`500 ms`) sınırından daha eskiyse `sar::ErrorCode::InvalidFieldValue` (veya açık hata metni) döner; asla bayat/geçersiz koordinat tahmin edilmez.
- **Kısmi Güncelleme**: `ATTITUDE` (10–20 Hz) ve `GLOBAL_POSITION_INT` (5–10 Hz) farklı anlarda gelir; her mesaj son bilinen diğer bileşenlerle birleştirilip tam `TelemetrySample` olarak saklanır (ilk her iki bileşen de görülene kadar poz sorgusu `not ready` döner).

### 5.4. Yerel UDP JSON RPC Sözleşmesi (`127.0.0.1:14542`, `rpc_server.hpp`)

`pi5-vision-sync` veya tanı betikleri `127.0.0.1:14542`'ye tek satırlık/tek datagram JSON gönderir ve yanıtta yine JSON alır (hata durumunda `{"ok":false,"error":"..."}`):

1. **Poz Sorgusu (`pose_at`)**:
   - İstek: `{"cmd":"pose_at","ts_mono_ms":123456789}` (opsiyonel `"req_id": 1` varsa yanıta aynen kopyalanır; `ts_mono_ms` verilmezse "en güncel an" kabul edilir).
   - Başarılı Yanıt:
     ```json
     {
       "ok": true,
       "req_id": 1,
       "ts_mono_ms": 123456789,
       "interpolated": true,
       "nearest_sample_age_ms": 12,
       "bracket_span_ms": 100,
       "pose": {
         "lat_deg": 40.905125,
         "lon_deg": 29.277744,
         "rel_alt_m": 32.4,
         "yaw_deg": 135.2,
         "roll_deg": -2.1,
         "pitch_deg": 1.4
       }
     }
     ```
2. **Sağlık & İstatistik (`health`)**:
   - İstek: `{"cmd":"health"}`
   - Başarılı Yanıt:
     ```json
     {
       "ok": true,
       "fc_uri": "serial:///dev/ttyAMA0:921600",
       "fc_connected": true,
       "mavlink_ok": true,
       "vehicle_sysid": 1,
       "vehicle_compid": 1,
       "last_vehicle_hb_age_ms": 210,
       "rx_packets": 1420,
       "tx_packets": 38,
       "dropped_packets": 2,
       "packet_loss_pct": 0.14,
       "rx_hz": 24.5,
       "pose_buffer_size": 256,
       "uptime_ms": 62500
     }
     ```

### 5.5. CLI Bayrakları & JSON Yapılandırma (`bridge_config.hpp`)

```text
sar_mav_bridge [--config bridge.json]
               [--fc-uri serial://auto:115200]
               [--gcs udp://192.168.1.50:14550]
               [--vision udp://127.0.0.1:14540]
               [--vision-writable]
               [--extra-out udp://...]
               [--rpc-port 14542]          # 0 ile kapatılabilir
               [--sysid 42] [--compid 191]
               [--no-companion-hb]
               [--verbose]
```
CLI parametreleri JSON yapılandırma dosyasındaki alanların üzerine yazar.

---

## 6. Code Style (C++20, Zero-Warning Cross-Platform)

```cpp
namespace sar::bridge {

[[nodiscard]] inline double wrapDegrees360(double deg) noexcept {
    if (!std::isfinite(deg)) {
        return 0.0;
    }
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) {
        r += 360.0;
    }
    return r;
}

} // namespace sar::bridge
```
- Tüm işletim sistemi dosya tanımlayıcıları / soketleri RAII ile sarmalanır (`FdHandle` / `SocketHandle`), kopyalanamaz (`= delete`), taşınabilir olur.
- Platform `#ifdef _WIN32` dalları yalnızca `serial_link.cpp`, `udp_link.cpp`, `tcp_link.cpp` ve `rpc_server.cpp` (ve ince soket yardımcısı) içinde tutulur; `MavlinkRouter`, `TelemetryBuffer`, `LinkUri` ve `BridgeConfig` %100 taşınabilir saf C++20 kalır.

---

## 7. Testing Strategy (GoogleTest + Canlı Simülatör Döngüsü)

Tüm birim testler donanım ve dış ağ olmadan **hem Windows MSVC x64 hem Raspberry Pi 5 Linux GCC** üzerinde geçmelidir:
1. `test_link_uri.cpp`: `serial://`, `serial://auto`, `udp://`, `udp-listen://`, `tcp://`, `tcp-server://` ayrıştırma ve hatalı port/baud/boş host reddi.
2. `test_telemetry_buffer.cpp`: Doğrusal lat/lon/alt/roll/pitch enterpolasyonu, `355° ↔ 5°` en kısa yay yaw sarma doğruluğu (`0°`), bayat örnek reddi (`> max_staleness_ms`), halka taşması (`capacity`), kısmi başlangıç koruması (`ATTITUDE` olmadan poz reddi).
3. `test_mavlink_router.cpp` (`MockLink` bellek içi çiftler):
   - Parçalanmış bayt akışlarından tam MAVLink paketi yeniden kurulumu (`gcs` ve `vision` alıcılarına eksiksiz 1'er çerçeve teslimi).
   - `gcs` kaynaklı `COMMAND_LONG` / `PARAM_SET` / `MISSION_COUNT` paketlerinin Pixhawk linkine çift yönlü geçişi.
   - `vision_read_only = true` iken `vision` kaynaklı `COMMAND_LONG` engellemesi (`vision_read_only = false` iken geçişi).
   - `MAV_TYPE_ONBOARD_CONTROLLER` (`sysid=42`) 1 Hz heartbeat yayımı ve gerçek araç heartbeat (`sysid=1`) timeout sonrası `mavlink_ok = false` düşüşü.
   - `seq` atlaması ile `dropped_packets` / `packet_loss_pct` hesabı ve üst link hata/yeniden bağlanma.
4. `test_rpc_server.cpp` & `test_loopback_links.cpp`:
   - Gerçek `127.0.0.1` UDP ve TCP loopback soketleriyle `UdpLink`/`TcpLink` çerçeve gidiş-dönüşü (Windows + POSIX).
   - `127.0.0.1` üzerinden `pose_at` (hem geçerli enterpolasyonlu hem bayat/boş hata JSON'u) ve `health` JSON şeması doğrulaması.
   - Canlı duman testi (`main()`): `sim/mock_arducopter.py --transport tcp --port ...` → `sar_mav_bridge.exe` → eşzamanlı UDP YKİ (`:14550`) + UDP Vision (`:14540`) + JSON RPC `:14542` `health`/`pose_at` sorgusu doğrulaması!

*(Fiziksel Pixhawk `TELEM2` `/dev/ttyAMA0` ve Pi 5 Linux `termios` loopback gerçek Pi 5 kartında doğrulama adımı olarak ayrı raporlanır; seri bayt okuma/yazma mantığı `MockLink` ve port açma hata yollarıyla Windows'ta test edilir.)*

---

## 8. Boundaries

- **Always (Her Zaman Yap)**:
  - `sar_mav_bridge` bağımlılıklarını minimal tut: sıfır Qt, sıfır OpenCV, sıfır Boost (`Asio` gereksiz karmaşıklık eklenmez).
  - Pixhawk `TELEM2` dokümantasyonunda **5V pininin kesinlikle bağlanmayacağını** kırmızı/kalın uyarıyla belirt.
  - Her link için ayrı `mavlink_status_t` kullan (`mavlink_parse_char_buffer` / `mavlink_msg_heartbeat_encode_status`).
  - Tüm testleri MSVC `/W4` ve GCC `-Wall -Wextra -Wpedantic` altında **sıfır uyarıyla** geçir.
- **Ask First (Önce Sor)**:
  - `127.0.0.1:14542` RPC şemasını (`pose_at`, `health`) bozan değişiklikler yapmak (`pi5-vision-sync` buna bağlanacak).
  - Üçüncü parti seri/ağ kütüphanesi (Boost, libserialport vb.) eklemek.
  - Varsayılan portları (`:14540`, `:14550`, `:14542`) değiştirmek.
- **Never (Asla Yapma)**:
  - `companion_pi5/` içine herhangi bir Qt başlığı veya bağımlılığı eklemek.
  - Seri port veya soket okumasında ana döngüyü kilitleyen uzun bloklayıcı bekleme kullanmak (her I/O `poll`/`WSAPoll` non-blocking olmalı).
  - Parçalı/tamamlanmamış MAVLink bayt dilimini UDP datagramına ham yazmak.

---

## 9. Success Criteria (Bitiş Koşulları)

1. `sar_mav_bridge` ve `sar_mav_bridge_tests` Windows MSVC 2022 x64 (`/W4`) üzerinde **sıfır uyarıyla** derlenir ve yeni birim + yerel soket testlerinin **%100'ü** (`sar_protocol_tests` + `gcs_core_tests` + `sar_mav_bridge_tests`) `ctest` içinde geçer.
2. `companion_pi5/mavlink_bridge` kodu `SarGcs`/Qt gerektirmeden CMake `-DSAR_BUILD_GCS=OFF -DSAR_BUILD_PI5_BRIDGE=ON` yapılandırmasıyla temiz derlenir ve Linux/Pi 5 POSIX yolları temiz ayrıştırılmıştır.
3. Yerel simülatör uçtan uca duman testinde `sim/mock_arducopter.py` → `sar_mav_bridge.exe` üzerinden hem **YKİ UDP (`SarGcs` alıcı)** hem **Vision UDP (`127.0.0.1:14540`)** ham MAVLink v2 telemetri alır, YKİ komutu Pixhawk simülatörüne döner ve `:14542` `pose_at` + `health` geçerli JSON döndürür.

---

## 10. Out of Scope (Sonraki Modüllere Bırakılanlar)

- Picamera2 + Ultralytics YOLO11 + SQLite Store-and-Forward + TCP `:14560` istemcisi → **`pi5-vision-sync`**.
- Kamera videosu RTSP/UDP akışı (Kanal 3) → **V2 Backlog**.
- Çoklu İHA (swarm sysid yönlendirme tablosu) → **V2 Backlog**.
