# `sar_mav_bridge` — Raspberry Pi 5 MAVLink v2 Yönlendirici ve Telemetri RPC Köprüsü

Pixhawk 2.4.8 (ArduCopter) ile Raspberry Pi 5 üzerindeki Python Vision (`127.0.0.1:14540`) ve Windows Yer Kontrol İstasyonu (`udp://<GCS_IP>:14550`) arasında çalışan **%100 Qt-bağımsız ve OpenCV-bağımsız C++20** MAVLink v2 köprüsü.

Temel yetenekler:
- Her bağlantı için izole `mavlink_status_t` ile paket sınırında tam MAVLink v2 yönlendirme (yarım bayt dilimi asla UDP'ye atılmaz).
- Varsayılan `vision_read_only = true` güvenlik kilidi (Python Vision soketinden Pixhawk'a uçuş komutu gönderilmesi engellenir; `--vision-writable` ile açılabilir).
- `127.0.0.1:14542` yerel UDP JSON RPC üzerinden `health` ve en kısa yay yaw enterpolasyonlu `pose_at` sorguları.
- Bağlantı kopmalarında `500 ms → 5000 ms` üstel geri çekilmeli otomatik yeniden bağlanma.

---

## ⚠️ KRİTİK DONANIM GÜVENLİK UYARISI (`TELEM2` UART)

> **KRİTİK UYARI: Pixhawk `TELEM2` 5V pinini KESİNLİKLE Raspberry Pi 5 GPIO'ya bağlamayın!**
>
> **Pixhawk `TELEM2` ↔ Raspberry Pi 5 GPIO UART bağlantısında YALNIZCA `TX`, `RX` ve `GND` bağlanır. `5V` (Pin 1) kesinlikle boş bırakılır!**
> Pixhawk kendi güç modülünden, Raspberry Pi 5 ise kendi harici 5V/5A UBEC beslemesinden ayrı ayrı beslenir. İki güç kaynağının 5V hatlarını GPIO üzerinden birleştirmek regülatörlere veya Pi 5 / Pixhawk kartlarına kalıcı donanım hasarı verir.

### Fiziksel Pin Eşlemesi (`TELEM2` → Raspberry Pi 5 40-pin GPIO)

| Pixhawk `TELEM2` (6-pin JST-GH / DF13) | Sinyal | Raspberry Pi 5 GPIO Başlığı | Not |
|---|---|---|---|
| **Pin 1** | **+5V** | **BAĞLANMAZ (BOŞ BIRAKIN)** | **KESİNLİKLE GPIO 5V'a bağlamayın!** |
| **Pin 2** | `TX` (Pixhawk çıkışı) | **Pin 10 / `GPIO15 (RXD)`** | Çapraz bağlantı (`TX → RX`) |
| **Pin 3** | `RX` (Pixhawk girişi) | **Pin 8 / `GPIO14 (TXD)`** | Çapraz bağlantı (`RX → TX`) |
| **Pin 6** | `GND` | **Pin 6 veya Pin 9 (`GND`)** | Ortak toprak referansı zorunlu |

*(Alternatif masaüstü / yedek bağlantı: Pixhawk Micro-USB portunu doğrudan Raspberry Pi 5 USB portuna bağlayarak `/dev/ttyACM0` veya `serial://auto:115200` kullanabilirsiniz.)*

---

## 1. Raspberry Pi 5 OS ve ArduPilot Ayarları

### 1.1. Raspberry Pi OS (64-bit) Seri Port Hazırlığı
1. `raspi-config` ile UART donanımını açıp seri konsolu kapatın:
   ```bash
   sudo raspi-config
   ```
   - **Interface Options → Serial Port**:
     - *"Would you like a login shell to be accessible over serial?"* → **No**
     - *"Would you like the serial port hardware to be enabled?"* → **Yes**
2. Kullanıcınıza seri port erişim izni verin ve yeniden oturum açın / yeniden başlatın:
   ```bash
   sudo usermod -aG dialout "$USER"
   sudo reboot
   ```
3. Doğrulama:
   - `TELEM2` UART cihazı: `/dev/ttyAMA0` (veya `/dev/serial0`)
   - Micro-USB cihazı: `/dev/ttyACM0` (veya `/dev/serial/by-id/...`)

### 1.2. ArduPilot (Pixhawk `TELEM2`) Parametreleri
Mission Planner veya `SarGcs` Parametre panelinden aşağıdaki ArduCopter parametrelerini doğrulayın:
- `SERIAL2_PROTOCOL = 2` *(MAVLink 2)*
- `SERIAL2_BAUD = 921` *(921600 baud; kararlılık için istenirse `115` = 115200 baud)*
- `SERIAL2_OPTIONS = 0`

---

## 2. Derleme Komutları (Qt-Bağımsız Headless & Windows)

### 2.1. Raspberry Pi 5 (64-bit Linux — CMake Preset veya Doğrudan Ninja)

**CMake Preset ile:**
```bash
cmake --preset linux-pi5
cmake --build --preset linux-pi5
ctest --preset linux-pi5
```

**Doğrudan headless komutlarla (`SarGcs`/Qt olmadan):**
```bash
cmake -B build_pi5 -S . -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DSAR_BUILD_GCS=OFF -DSAR_BUILD_PI5_BRIDGE=ON -DSAR_BUILD_TESTS=ON
cmake --build build_pi5 --target sar_protocol sar_protocol_tests sar_mav_bridge sar_mav_bridge_tests
ctest --test-dir build_pi5 --output-on-failure
```

### 2.2. Windows (MSVC 2022 x64 — Simülatör / SITL Geliştirme)
```bat
cmd /c '"C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" > nul && cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64" -DSAR_BUILD_TESTS=ON -DSAR_BUILD_GCS=ON -DSAR_BUILD_PI5_BRIDGE=ON && cmake --build build --target sar_protocol sar_protocol_tests SarGcs gcs_core_tests sar_bridge_core sar_mav_bridge sar_mav_bridge_tests && ctest --test-dir build --output-on-failure'
```

---

## 3. Pi 5 Kurulumu (`bridge.json` + `systemd`)

1. Derlenen ikiliyi `/usr/local/bin/sar_mav_bridge` konumuna kurun:
   ```bash
   sudo install -m 0755 build/linux-pi5/companion_pi5/mavlink_bridge/sar_mav_bridge /usr/local/bin/sar_mav_bridge
   ```
   *(Manuel `build_pi5` kullandıysanız `build_pi5/companion_pi5/mavlink_bridge/sar_mav_bridge` yolunu kullanın.)*

2. Örnek yapılandırmayı kopyalayın ve saha değerlerini düzenleyin:
   ```bash
   sudo mkdir -p /etc/sar-mav-bridge
   sudo cp companion_pi5/mavlink_bridge/config/bridge.json.example /etc/sar-mav-bridge/bridge.json
   sudo nano /etc/sar-mav-bridge/bridge.json
   ```
   Saha uçuşu için tipik düzenleme:
   - `"fc_uri"`: `"serial:///dev/ttyAMA0:921600"` *(TELEM2 UART)* veya `"serial://auto:115200"` *(USB/otomatik tarama)*
   - `"gcs_uri"`: `"udp://192.168.1.50:14550"` *(Windows YKİ bilgisayarının Wi-Fi IP adresi)*

3. `systemd` servisini etkinleştirin:
   ```bash
   sudo cp companion_pi5/mavlink_bridge/deploy/sar-mav-bridge.service /etc/systemd/system/sar-mav-bridge.service
   sudo systemctl daemon-reload
   sudo systemctl enable --now sar-mav-bridge
   sudo systemctl status sar-mav-bridge
   journalctl -u sar-mav-bridge -f
   ```

---

## 4. CLI Bayrakları ve Desteklenen URI Biçimleri

CLI bayrakları `--config` JSON dosyasındaki alanların üzerine yazar:

| Bayrak | Varsayılan | Açıklama |
|---|---|---|
| `-h`, `--help` | — | Kullanım bilgisini yazdırır ve `0` ile çıkar |
| `--config <path>` | — | JSON yapılandırma dosyasını yükler |
| `--fc-uri <uri>` | `serial://auto:115200` | Pixhawk giriş URI'si (`serial://`, `tcp://`, `udp://`, `udp-listen://`) |
| `--gcs <uri>` | `udp://127.0.0.1:14550` | YKİ bağlantısı (`udp://`, `udp-listen://`, `tcp://`, `tcp-server://`) |
| `--vision <uri>` | `udp://127.0.0.1:14540` | Yerel Python Vision bağlantısı (`""` ile kapatılır) |
| `--vision-writable` | `false` (`vision_read_only=true`) | Vision soketinden Pixhawk'a yazma kilidini kaldırır |
| `--extra-out <uri>` | `[]` | Tekrarlanabilir ek YKİ/SITL ayna çıkışı |
| `--rpc-port <port>` | `14542` | Yerel UDP JSON RPC portu (`0` ile kapatılır) |
| `--rpc-host <host>` | `127.0.0.1` | UDP JSON RPC dinleme adresi |
| `--sysid <1..255>` | `42` | Companion MAVLink system ID |
| `--compid <1..255>` | `191` | Companion MAVLink component ID (`MAV_COMP_ID_ONBOARD_COMPUTER`) |
| `--no-companion-hb` | `false` | 1 Hz companion `HEARTBEAT` yayınını kapatır |
| `--duration-ms <ms>` | `0` | Belirtilen süre (ms) sonunda temiz çıkış (`0` = `SIGINT`/`SIGTERM` gelene dek) |
| `--verbose` | `false` | Başlangıç ayarlarını ve ~2 saniyede bir sağlık özetini yazdırır |

Desteklenen URI şemaları:
- `serial:///dev/ttyAMA0:921600`, `serial:///dev/ttyACM0:115200`, `serial://COM3:115200`, `serial://auto:115200` (`ttyAMA*` için baud verilmezse varsayılan `921600`, diğerleri için `115200`)
- `udp://<host>:<port>`
- `udp-listen://<bind_ip>:<port>[?peer=ip:port]`
- `tcp://<host>:<port>`
- `tcp-server://<bind_ip>:<port>`

---

## 5. Yerel UDP JSON RPC Sözleşmesi (`127.0.0.1:14542`)

### 5.1. Sağlık ve İstatistik (`health`)
İstek:
```json
{"cmd":"health","req_id":1}
```
Yanıt:
```json
{
  "ok": true,
  "req_id": 1,
  "fc_uri": "serial:///dev/ttyAMA0:921600",
  "fc_connected": true,
  "mavlink_ok": true,
  "vehicle_sysid": 1,
  "vehicle_compid": 1,
  "last_vehicle_hb_age_ms": 120,
  "rx_packets": 1420,
  "tx_packets": 38,
  "dropped_packets": 0,
  "rejected_vision_packets": 0,
  "packet_loss_pct": 0.0,
  "rx_hz": 24.5,
  "pose_buffer_size": 256,
  "uptime_ms": 62500
}
```

### 5.2. Zaman Eşlemeli Poz Sorgusu (`pose_at`)
İstek (`ts_mono_ms` verilmezse en güncel köprü zaman damgası kullanılır):
```json
{"cmd":"pose_at","req_id":2}
```
Yanıt:
```json
{
  "ok": true,
  "req_id": 2,
  "ts_mono_ms": 12345,
  "interpolated": true,
  "nearest_sample_age_ms": 18,
  "bracket_span_ms": 95,
  "pose": {
    "lat_deg": 40.905125,
    "lon_deg": 29.277744,
    "rel_alt_m": 35.0,
    "yaw_deg": 90.4,
    "roll_deg": -2.1,
    "pitch_deg": 1.4
  }
}
```

---

## 6. Windows SITL / Mock Döngü Testi (`sim/mock_arducopter.py`)

Terminal 1 — ArduCopter simülatörünü TCP sunucusu olarak başlatın:
```bat
python sim\mock_arducopter.py --transport tcp --host 127.0.0.1 --port 5760
```

Terminal 2 — `sar_mav_bridge.exe` köprüsünü başlatın:
```bat
build\companion_pi5\mavlink_bridge\sar_mav_bridge.exe ^
  --fc-uri tcp://127.0.0.1:5760 ^
  --gcs udp://127.0.0.1:14550 ^
  --vision udp://127.0.0.1:14540 ^
  --rpc-port 14542 ^
  --verbose
```

Terminal 3 — UDP RPC üzerinden canlı sağlık ve poz sorgusu:
```bat
python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.settimeout(2); s.sendto(b'{\"cmd\":\"health\",\"req_id\":1}',('127.0.0.1',14542)); print(s.recv(4096).decode()); s.sendto(b'{\"cmd\":\"pose_at\",\"req_id\":2}',('127.0.0.1',14542)); print(s.recv(4096).decode())"
```
