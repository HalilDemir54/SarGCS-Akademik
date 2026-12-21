# Proje Kuralları ve Kalıcı Hafıza (`AGENTS.md`)

Bu dosya Antigravity tarafından her oturumda otomatik yüklenir. **Token tasarrufu için kısa tutulur**; ayrıntılı teknik tasarım, protokoller ve ilerleme listesi [PROJECT_CONTEXT.md](./PROJECT_CONTEXT.md) dosyasındadır.

---

## 1. Proje Kimliği
- **Proje**: Arama ve Kurtarma Operasyonlarında Kullanılacak İnsansız Hava Aracı

---

## 2. Kesinleşmiş Mimari Kararlar (Değişmedikçe Yeniden Sorma)

1. **Yer Kontrol İstasyonu (YKİ / GCS)**:
   - **C++20 + Qt 6 Widgets + CMake + Ninja** (MSVC 2022 x64).
   - Mission Planner'ın yerini alacak tam teşekküllü ArduCopter YKİ + Arama-Kurtarma (SAR) offline harita, tespit pini ve yerel VLM arayüzü.
2. **Uçuş Kontrolcüsü ve Kumanda**:
   - **Pixhawk 2.4.8** (FMUv2), **ArduCopter** firmware, **M8N GPS**, **Flysky i6** (2.4 GHz) manuel kumanda.
3. **Raspberry Pi 5 (Raspberry Pi OS 64-bit — Companion Computer)**:
   - **C++20 MAVLink Köprüsü**: Pixhawk `TELEM2` UART ↔ yerel UDP `127.0.0.1:14540` (Pi 5 içi servisler) & Wi-Fi UDP `<GCS_IP>:14550` (YKİ).
   - **Python Ultralytics YOLO11**: Doğrudan Python/Ultralytics ile koşar (ekip Pi 5 64-bit üzerinde YOLO11n ile **40 FPS** ölçmüştür). Şu an NCNN/ONNX dönüşümü yapılmayacaktır; yalnızca uçuş yükünde FPS < 15 düşerse opsiyonel B planı olarak değerlendirilir.
   - **Kamera**: Pi Camera Module 3 Wide (`720p`); titreşim kaynaklı bulanıklığı önlemek için odak **manuel sonsuza kilitlenir** (`AfMode=Manual`, `LensPosition=0.0`).
   - **Store-and-Forward Senkronizasyon**: Her tespit (meta + JPEG + hesaplanan WGS84 koordinat) Pi 5 üzerinde **SQLite**'a yazılır, TCP `:14560` üzerinden UUID `ACK` mekanizmasıyla YKİ'ye aktarılır. Wi-Fi koptuğunda tespitler biriktirilir, bağlantı gelince toplu senkronize edilir.
4. **Yerel VLM (Gemma 4 E4B) — Tak-Çalıştır (Turnkey) Dağıtım**:
   - YKİ'yi kuran her Windows PC'de ek Ollama/kurulum gerekmeden doğrudan çalışmalıdır.
   - Dağıtım paketinde `runtime/llama/llama-server.exe` (Vulkan + CPU fallback) ve `models/gemma4-e4b/` (GGUF + `mmproj`) gömülü gelir.
   - YKİ açıldığında `llama-server` arka planda `QProcess` ile `127.0.0.1` üzerinde otomatik başlatılır ve asenkron HTTP kuyruğu üzerinden beslenir.
   - **Fail-safe (B Planı)**: VLM süreci çökerse, gecikirse veya model dosyası yoksa harita, telemetri, pinler ve fotoğraf gösterimi kesintisiz çalışmaya devam eder. Çıktı tıbbi tanı değil, sabit alanlı karar destek betimlemesidir.

---

## 3. Ölçülebilir KPI Hedefleri (Hedef Metrikler)
- **Pi 5 Çıkarım Hızı**: Uçuş sırasında (MAVLink + GPS eşleme aktif) 720p'de **≥ 15 FPS**
- **Tespit Doğruluğu**: İHA bakışlı test setinde insan sınıfı **mAP@0.5 ≥ %60**
- **Konumlandırma Hatası**: Ortalama sapma **≤ 10 m**; tekrar eden pin oranı **≤ %10** (başlangıç yarıçapı `5 m`)
- **Aktarım & Menzil**: Tespitten pine gecikme **≤ 5 sn**; Wi-Fi telemetri menzili **≥ 100 m**
- **Yerel VLM (Gemma 4 E4B)**: Fotoğraf başına **≤ 30 sn**; 50 fotoğraflık sette ekip etiketiyle uyum **≥ %70**
- **Bütünleşik Sistem**: Dış mekân senaryolarında uçtan uca tamamlanma oranı **≥ %80**

---

## 4. Geliştirme PC Ortamı
- **Donanım**: Windows, 12 GB RAM, 4 mantıksal çekirdek, NVIDIA GeForce 940MX (2 GB VRAM).
- **Başlangıçta Kurulu**: `CMake`, `Git`, `Python 3.14`, `winget`.
- **Kurulması Gerekenler**: MSVC 2022 Build Tools (C++), Ninja, Qt 6.8 LTS (Widgets), `llama-server` + Gemma 4 E4B GGUF. Adımlar için bkz. [docs/SETUP_WINDOWS.md](./docs/SETUP_WINDOWS.md).

---

## 5. Çalışma ve Token Tasarrufu Kuralları
1. **Önce Hafızayı Oku**: Her yeni görev veya oturum başında tüm projeyi baştan taramak yerine önce [PROJECT_CONTEXT.md](./PROJECT_CONTEXT.md) dosyasını oku.
2. **Hafızayı Güncel Tut**: Yeni bir mimari karar, dosya yapısı değişikliği, protokol güncellemesi veya faz tamamlanması olduğunda [PROJECT_CONTEXT.md](./PROJECT_CONTEXT.md) içindeki ilgili bölümü ve ilerleme listesini güncelle.
3. **Mühendislik İş Akışı**: Kurulu `superpowers` ve `agent-skills` pratiklerine uy: **Spec → Plan → Incremental TDD Build → Verify → Review**.
4. **Sadece Kodlanan ve Ölçülen Gerçeği Raporla**: Derlenmemiş/test edilmemiş kodu çalışıyor gibi sunma; donanım testi gerektiren adımları simülasyon/SITL testinden açıkça ayır.
