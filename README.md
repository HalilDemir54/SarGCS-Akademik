# SarGCS — Arama ve Kurtarma İHA Yer Kontrol İstasyonu

Arama ve kurtarma operasyonları için geliştirilmiş çok platformlu Yer Kontrol İstasyonu (YKİ), yardımcı bilgisayar (Raspberry Pi 5) köprüsü ve mekanik kanopi tasarımı.

---

## Sistem Mimarisi ve Bileşenler

- **`gcs_cpp/`** — **Windows Yer Kontrol İstasyonu (C++20 + Qt 6 Widgets)**
  - MAVLink v2 bağlantı yönetimi (`UDP`, `Serial/Micro-USB`, `TCP`), PFD/HUD, failsafe monitör ve otomatik yeniden bağlanma
  - Saf C++ çevrimdışı harita (Esri Uydu / OSM / OpenTopoMap, SQLite tile cache)
  - Otomatik SAR tarama ızgarası (Lawnmower) ve yörünge (Orbit) görev planlayıcı, yükleme öncesi doğrulama, `QGC WPL 110` dışa/içe aktarma, Geofence (`FENCE_*`)
  - Kategorili parametre editörü, değişenler filtresi, geri alma ve güvenlik denetimi
  - Canlı telemetri grafikleri (`QPainter`) ve SQLite/CSV uçuş kaydı
  - **3 renkli triyaj ve risk analizi** (`Kırmızı`: Acil, `Sarı`: Geciktirilebilir, `Yeşil`: Bekleyebilir) + manuel operatör düzeltme
  - Canlı Pi 5 MJPEG kamera izleme paneli
  - **Yerel VLM (Gemma 4 E4B)** karar destek motoru (`QProcess` ile `llama-server.exe`, varsayılan kapalı; araç çubuğundan aç/kapat; fail-safe B Planı)
- **`common/`** — **Ortak C++20 `sar_protocol` Kütüphanesi**
  - 2 eksenli kamera/gimbal WGS84 konumlandırma (`attitude_compensated` / `level_vehicle`)
  - 5 m mekânsal tekilleştirme (dedup), `SAR1` TCP çerçeveleme ve RTT saat senkronizasyonu
- **`companion_pi5/mavlink_bridge/`** — **Raspberry Pi 5 C++20 MAVLink v2 Köprüsü**
  - Pixhawk `TELEM2` UART veya Micro-USB (`serial://auto:115200`)
  - Tam çift yönlü çoklu bağlantı: Router Wi-Fi, Telefon 4.5G + Tailscale VPN ve opsiyonel SiK/LoRa RF seri modül desteği
- **`companion_pi5/vision_service/`** — **Raspberry Pi 5 Python Görüntü & Store-and-Forward Servisi**
  - `Picamera2` (`720p`, manuel ∞ odak) + Ultralytics **YOLO11n** insan tespiti + ardışık kare doğrulama
  - SQLite WAL **Store-and-Forward** kuyruğu (bağlantı koptuğunda tespitler kaybolmaz)
  - Çoklu `gcs_hosts` failover + **otomatik Tailscale peer keşfi**
  - Adaptif `720p @ 20–30 FPS` MJPEG canlı yayın (`/stream.mjpg`, `/status`, `/config`)
- **`cad/F450_SAR_Canopy/`** — **Mekanik Tasarım (SolidWorks + Baskıya Hazır STL)**
  - Çift katlı F450 kanopi (Pixhawk 2.4.8 alt kat + Pi 5 üst kat)
  - Pi Camera Module 3 Wide titreşim sönümlemeli yuva
  - Vidasız PLA+ uyumlu pim seti (`03_Vidasiz_Pim_Seti/`)

---

## Modeller (Repo Dışı — Manuel İndirme)

Büyük model ağırlıkları (`.gguf`, `.pt`) ve derlenmiş `dist/` paketleri Git reposuna **dahil edilmez**:

| Bileşen | Model Dosyası | Hedef Klasör / Not |
|---|---|---|
| **Windows YKİ (Yerel VLM, opsiyonel)** | `gemma-4-E4B-it-Q4_K_M.gguf` *(veya `IQ4_XS` / `Q4_0`)* | `models/gemma4-e4b/` *(taşınabilir pakette: `SarGcs_Win64/models/gemma4-e4b/`)* |
| **Windows YKİ (Görsel projektör)** | `mmproj-F16.gguf` *(ana modelle aynı Hugging Face reposundan)* | `models/gemma4-e4b/` |
| **Raspberry Pi 5 (İnsan tespiti)** | `yolo11n.pt` | Ultralytics ilk çalıştırmada otomatik indirir |

> **B Planı:** Gemma 4 E4B dosyaları olmadan da `SarGcs.exe` eksiksiz çalışır; harita, telemetri, canlı kamera, tespit pinleri ve manuel triyaj kesintisiz kullanılır.

---

## Hızlı Başlangıç

- **Windows Geliştirme Ortamı:** [docs/SETUP_WINDOWS.md](docs/SETUP_WINDOWS.md)
- **Taşınabilir Windows Paketleme:** `scripts/package_windows.ps1`
- **Pi 5 Tek Komutluk Tak-Çalıştır Kurulum:**
  ```bash
  sudo bash companion_pi5/setup_pi5_turnkey.sh --install-tailscale
  ```
- **Saha Kullanım Rehberi (Router / Telefon 4.5G + Tailscale / RF):** [docs/SAHA_TAK_CALISTIR.md](docs/SAHA_TAK_CALISTIR.md)
- **Mimari & Kalıcı Proje Notları:** [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md)

---

## Lisans ve Telif Hakkı

**Tüm Hakları Saklıdır (All Rights Reserved).**  
Bu depodaki tüm kaynak kodlar, CAD tasarımları, scriptler ve dokümantasyon yalnızca **inceleme amaçlı** görüntülemeye açıktır. Telif hakkı sahibinin önceden alınmış **açık yazılı izni olmaksızın** kopyalanması, değiştirilmesi, dağıtılması, ticari/akademik/kişisel projelerde kullanılması veya yeniden yayınlanması kesinlikle yasaktır. Ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
