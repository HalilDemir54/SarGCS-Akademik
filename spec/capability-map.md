# Capability Map: SAR İHA SAR İHA & C++ YKİ (V1)

> **Durum**: Aktif Geliştirme (`sar-protocol`, `pi5-mavlink-bridge`, `gcs-core` ve `gcs-sar-pins` V1 Tamamlandı)  
> **Son Güncelleme**: 2026-11-23

---

## 1. Modül Haritası ve Bağımlılık Sırası

| Module ID | Sorumluluk | Depends on |
|---|---|---|
| `sar-protocol` | Ortak C++20 geo-math (Piksel→WGS84, Haversine, 5 m dedup) + SAR TCP `:14560` ikili çerçeve (`JSON + JPEG + ACK`) + RTT saat eşleme + sabit `VlmAssessment` şeması | — |
| `pi5-mavlink-bridge` | Pi 5 C++20 esnek MAVLink v2 köprüsü (`TELEM2` UART + doğrudan Micro-USB `/dev/ttyACM0` + Wi-Fi UDP/TCP ↔ yerel `127.0.0.1:14540` & YKİ `:14550`) + zaman damgalı telemetri tamponu | — |
| `gcs-core` | Windows C++20 + Qt 6 Widgets ArduCopter YKİ çekirdeği: MAVLink v2 (UDP / Serial Micro-USB / TCP), PFD/HUD, uçuş modu/ARM/RTL/Param/Mission/Geofence, saf C++ `QPainter` offline slippy-tile harita + rota, SQLite oturum kaydı | `sar-protocol` |
| `gcs-sar-pins` | YKİ SAR TCP `:14560` sunucusu, tespit pin katmanı, Pin Pop-up (fotoğraf/bbox/koordinat/operatör doğrulama), Pi 5 sağlık paneli, deney CSV & Ground-Truth aracı | `sar-protocol`, `gcs-core` |
| `gcs-vlm-engine` | Turnkey `VlmSupervisor` (`QProcess` ile `llama-server.exe`), akıllı ROI kırpma (`384×384` / `512×512`) + Gemma 4 E4B sabit alanlı JSON istemi, B Planı fail-safe, `windeployqt6` paketleme | `gcs-sar-pins` |
| `pi5-vision-sync` | Pi 5 Python servisi: Picamera2 (`AfMode=Manual`, `LensPosition=0.0`) + Ultralytics YOLO11 + timestamp sync + Piksel→WGS84 + 5 m dedup + SQLite Store-and-Forward | `sar-protocol`, `pi5-mavlink-bridge` |

**İnşa Sırası (Bağımlılık Grafiği — Döngüsüz)**:

```text
sar-protocol ──┬──► gcs-core ──► gcs-sar-pins ──► gcs-vlm-engine
               │
pi5-mavlink-bridge ──┴──────────────────────────► pi5-vision-sync
```

`sar-protocol` → (`pi5-mavlink-bridge` ∥ `gcs-core`) → `gcs-sar-pins` → (`gcs-vlm-engine` ∥ `pi5-vision-sync`)

---

## 2. Kesinleşmiş Global Mimari Kilitler

1. **Offline Harita Motoru (`gcs-core`)**: **Seçenek A — Saf C++ `QPainter` Slippy-Tile Harita Widget'ı** (`QtWebEngine`/Chromium yok; yerel disk/SQLite tile önbelleği, 12 GB RAM üzerinde Gemma 4 E4B ile birlikte akıcı çalışır).
2. **V1 / V2 Kapsam Ayrımı**:
   - **V1**: Canlı harita, rota, geofence, PFD/HUD, tam telemetri, uçuş modu/ARM-DISARM/RTL/LOITER/LAND, waypoint görev yükleme/indirme, parametre okuma/yazma, MAVLink konsol, SAR pin/pop-up/VLM/CSV deney araçları.
   - **V2 (Ertelendi)**: Pixhawk firmware flashlayıcı, 6-eksen ivmeölçer/pusula kalibrasyon sihirbazı, opsiyonel canlı video akışı.
3. **Windows Derleme Hedefi**: Tüm Windows MSVC derlemeleri `x64` (`msvc2022_64`, `Launch-VsDevShell.ps1 -Arch amd64 -HostArch amd64`) hedefler.
4. **Kamera Montajı & Pi 5 Yük Dağılımı**: 2-eksen ayarlanabilir kamera açısı + ileriye dönük 2/3-eksen gimbal (`BodyFixed` / `EarthStabilized` / `EarthYawStabilized`) protokol seviyesinde desteklenir; Pi 5 yalnızca tek tam-kare JPEG yollar, ROI kırpma ve ağır işlemler YKİ'de yapılır.

---

## 3. Modül Spesifikasyonu İndeksi

| Module ID | Spec Dosyası | Durum |
|---|---|---|
| `sar-protocol` | [SPEC-sar-protocol.md](./SPEC-sar-protocol.md) | Tamamlandı — Test Edildi (32/32 CTest) |
| `pi5-mavlink-bridge` | [SPEC-pi5-mavlink-bridge.md](./SPEC-pi5-mavlink-bridge.md) | Tamamlandı — Test Edildi (`18/18` `sar_mav_bridge_tests` / `95/95` tam CTest + `50/50` Qt-siz headless CTest + canlı `mock_arducopter.py` TCP/UDP/RPC loopback; fiziksel Pi 5 GCC & Pixhawk `TELEM2` saha testi bekliyor) |
| `gcs-core` | [SPEC-gcs-core.md](./SPEC-gcs-core.md) | Tamamlandı — Test Edildi (77/77 CTest: 32 `sar_protocol` + 45 `gcs_core`, `SarGcs.exe` + `sim/mock_arducopter.py`) |
| `gcs-sar-pins` | [SPEC-gcs-sar-pins.md](./SPEC-gcs-sar-pins.md) | Tamamlandı — Test Edildi (`14` yeni SAR testi / `59` `gcs_core_tests` / `109/109` tam CTest + canlı `sim/mock_pi5_vision.py` TCP `:14560` E2E; fiziksel Pi 5 Wi-Fi & gerçek kamera saha testi bekliyor) |
| `gcs-vlm-engine` | `spec/SPEC-gcs-vlm-engine.md` | Planlandı |
| `pi5-vision-sync` | `spec/SPEC-pi5-vision-sync.md` | Planlandı |
