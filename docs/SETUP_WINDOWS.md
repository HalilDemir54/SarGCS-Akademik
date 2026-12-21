# Windows Sıfırdan Geliştirme Ortamı Kurulum Rehberi

Bu rehber, **C++20 + Qt 6 Widgets YKİ (GCS)** ve gömülü **Gemma 4 E4B (`llama-server`)** geliştirme ortamını mevcut Windows bilgisayarınızda sıfırdan kurmak için adım adım hazırlanmıştır.

---

## 0. Mevcut Durum ve Kurulacaklar Özeti

Sistemde yapılan taramada şu an yalnızca **Git**, **CMake** ve **Python 3.14** tespit edilmiştir. Kurulması gereken araçlar aşağıdadır:

| Bileşen | Mevcut Durum | Kurulacak Sürüm / Araç | Ne İşe Yarar? |
|---|---|---|---|
| **Git** | Kurulu | — | Kaynak kod ve CMake `FetchContent` bağımlılıkları |
| **CMake** | Kurulu | — | C++ / Qt 6 derleme yapılandırması |
| **Python** | Kurulu (`3.14`) | — | `aqtinstall` ile hızlı Qt kurulumu ve test/sim araçları |
| **winget** | Kurulu | — | Windows paket yöneticisi |
| **C++ Derleyici** | Eksik | **Visual Studio 2022 Build Tools (MSVC x64)** | Windows üzerinde Qt 6 ile C++20 derlemek için |
| **Derleme Aracı** | Eksik | **Ninja** | Çok çekirdekli hızlı C++ derleme motoru |
| **Qt Çerçevesi** | Eksik | **Qt 6.8.3 LTS (`win64_msvc2022_64`)** | Widgets YKİ arayüzü, Ağ, SQLite, Serial, Positioning |
| **Yerel VLM Motoru** | Eksik | **`llama.cpp` (`win-vulkan-x64`) + Gemma 4 E4B GGUF** | İnternetsiz, tak-çalıştır yerel durum betimlemesi |

---

## Adım 1 — C++20 Derleyicisi (MSVC 2022) ve Ninja Kurulumu

PowerShell penceresi açın ve aşağıdaki komutları sırayla çalıştırın:

```powershell
# 1. Ninja derleme aracını kur
winget install --id Ninja-build.Ninja --exact --accept-source-agreements --accept-package-agreements

# 2. Visual Studio 2022 Build Tools + Masaüstü C++ araç takımını (MSVC x64 + Windows SDK) kur
winget install --id Microsoft.VisualStudio.2022.BuildTools --exact --accept-source-agreements --accept-package-agreements --override "--wait --passive --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
```

> **İsteğe bağlı (Görsel IDE isteyenler için)**: Sadece komut satırı/VS Code/Antigravity kullanacaksanız yukarıdaki `BuildTools` yeterlidir (~6-8 GB). Tam Visual Studio IDE arayüzü isterseniz `Microsoft.VisualStudio.2022.BuildTools` yerine `Microsoft.VisualStudio.2022.Community` paketini aynı `--override` parametreleriyle kurabilirsiniz.

### Doğrulama
Kurulum bittikten sonra Başlat menüsünden **"Developer PowerShell for VS 2022"** (veya `x64 Native Tools Command Prompt`) açıp şunları doğrulayın:

```powershell
cl
cmake --version
ninja --version
```

> **Not**: Normal PowerShell'de `cl` bulunmazsa, x64 ortamını yüklemek için tek satırda şunu çalıştırabilirsiniz (veya VS Code / CMake Presets otomatik bulur):
> `& "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\Common7\Tools\Launch-VsDevShell.ps1" -Arch amd64 -HostArch amd64`

---

## Adım 2 — Qt 6.8 LTS (Widgets + MSVC 2022 64-bit) Kurulumu

İki yöntemden **birini** seçin. Yöntem A hesap açma gerektirmez ve çok daha hızlıdır.

### Yöntem A: `aqtinstall` ile Komut Satırından Hızlı Kurulum (Önerilen)

```powershell
# 1. aqtinstall aracını yükle
python -m pip install --upgrade aqtinstall

# 2. Qt 6.8.3 (MSVC 2022 64-bit) + SerialPort + Positioning modüllerini C:\Qt altına kur
python -m aqt install-qt windows desktop 6.8.3 win64_msvc2022_64 -O C:\Qt -m qtserialport qtpositioning
```

*(Not: `QtWidgets`, `QtNetwork`, `QtSql` (`QSQLITE`), `QtConcurrent` ve `QtCore` çekirdek paketin içinde otomatik gelir.)*

### Yöntem B: Resmi Qt Online Installer ile Görsel Kurulum (Qt Creator Dahil)

1. `https://www.qt.io/download-qt-installer-oss` adresinden resmi **Qt Online Installer**'ı indirin ve ücretsiz Qt hesabıyla giriş yapın.
2. **Custom Installation** seçin, kurulum yolunu `C:\Qt` bırakın.
3. Ağaç menüden şu kutucukları işaretleyin:
   - `Qt` → **`Qt 6.8.3`** (veya en güncel `6.8 LTS`):
     - **`MSVC 2022 64-bit`** *(Zorunlu)*
     - `Additional Libraries` → **`Qt Serial Port`** *(Pixhawk USB doğrudan bağlantısı için)*
     - `Additional Libraries` → **`Qt Positioning`** *(İsteğe bağlı koordinat yardımcıları için)*
   - `Developer and Designer Tools` altında isterseniz **`Qt Creator`** ve **`Debugging Tools for Windows`** seçebilirsiniz.

### Ortam Değişkenlerini (PATH ve CMAKE_PREFIX_PATH) Kalıcı Ayarlama

Kurulum `C:\Qt\6.8.3\msvc2022_64` altına indikten sonra PowerShell'de şu komutları çalıştırın (kullanıcı ortam değişkenlerine ekler):

```powershell
$qtDir = "C:\Qt\6.8.3\msvc2022_64"
[Environment]::SetEnvironmentVariable("CMAKE_PREFIX_PATH", $qtDir, "User")
$oldPath = [Environment]::GetEnvironmentVariable("Path", "User")
if ($oldPath -notlike "*$qtDir\bin*") {
    [Environment]::SetEnvironmentVariable("Path", "$oldPath;$qtDir\bin", "User")
}
```

Yeni bir PowerShell penceresi açıp doğrulayın:
```powershell
qmake --version
windeployqt6 --help | Select-Object -First 5
```

---

## Adım 3 — Harici C++ Kütüphaneleri (Manuel Kurulum Gerekmez!)

`vcpkg` veya manuel DLL derleme karmaşasına girilmeyecektir. Proje kurulduğunda `CMakeLists.txt` şu bağımlılıkları otomatik yönetecektir:

- **MAVLink v2 C Headers** (`mavlink/c_library_v2`, `ardupilotmega` diyalekti): CMake `FetchContent` ile otomatik çekilir (header-only).
- **nlohmann/json**: CMake `FetchContent` ile otomatik çekilir (SAR TCP protokolü ve VLM JSON parse için).
- **QCustomPlot** (veya özel `QPainter` grafikleri): Telemetri/sinyal grafikleri için kaynak dosya olarak projeye dahil edilir.
- **SQLite**: Qt 6'nın dahili **`QSQLITE`** sürücüsü (`Qt6::Sql`) ile doğrudan gelir; ekstra kurulum gerekmez.

---

## Adım 4 — Yerel Gemma 4 E4B Motoru (`llama-server`) Kurulumu

Hedefimiz **YKİ'yi kuran her bilgisayarda Ollama veya harici kurulum gerektirmeden** Gemma 4 E4B'nin doğrudan çalışmasıdır. Bunun için **`llama.cpp`** projesinin resmi tek parçalık `llama-server.exe` motorunu kullanacağız.

### 4.1. `llama-server` İndirme (Vulkan + Otomatik CPU Fallback)
1. Resmi sürüm sayfasını açın: `https://github.com/ggml-org/llama.cpp/releases`
2. Windows için **`llama-<sürüm>-bin-win-vulkan-x64.zip`** dosyasını indirin (örneğin `llama-b12541-bin-win-vulkan-x64.zip`).
   - *Neden `win-vulkan-x64`?* NVIDIA, AMD ve Intel GPU'ları ek CUDA Toolkit kurulumu gerektirmeden hızlandırır; GPU belleği yetmezse veya eski sistemlerde otomatik CPU katmanlarına düşer.
3. ZIP içeriğini proje içinde şu klasöre çıkarın:
   `<REPO_ROOT>\gcs_cpp\third_party\llama\` (içinde `llama-server.exe` ve `.dll` dosyaları bulunmalı; paketleme aşamasında `runtime\llama\` olarak kopyalanacaktır).

### 4.2. Gemma 4 E4B Model Dosyalarını Yerleştirme
Gemma 4 E4B görsel-dil (multimodal) modelidir; **iki GGUF dosyası** gerektirir:
1. Ana dil/model ağırlığı (örn. `gemma-4-E4B-it-Q4_K_M.gguf` veya daha hafif `IQ4_XS` / `Q4_0`)
2. Görsel projektör dosyası (`mmproj-*.gguf`, örn. `mmproj-model-f16.gguf` veya `mmproj-F16.gguf`)

Bu iki dosyayı şu klasöre koyun:
`<REPO_ROOT>\models\gemma4-e4b\`

### 4.3. Tek Komutla Bağımsız Test (YKİ Dışında Doğrulama)
```powershell
cd <REPO_ROOT>
.\gcs_cpp\third_party\llama\llama-server.exe `
  -m .\models\gemma4-e4b\gemma-4-E4B-it-Q4_K_M.gguf `
  --mmproj .\models\gemma4-e4b\mmproj-F16.gguf `
  --host 127.0.0.1 --port 8081 -c 4096
```
Tarayıcıdan `http://127.0.0.1:8081/health` adresine girildiğinde `{"status":"ok"}` yanıtı dönüyorsa yerel VLM motorunuz hazırdır (sonrasında kapatabilirsiniz; YKİ bunu otomatik başlatıp kapatacaktır).

> **Mevcut Laptop Donanımı Uyarısı (12 GB RAM + 940MX 2 GB VRAM)**:
> 940MX'in 2 GB VRAM'i tüm Gemma 4 E4B katmanlarını GPU'ya sığdırmaya yetmez; model ağırlıklı olarak sistem RAM'i ve CPU üzerinde çalışacaktır. **≤ 30 sn/fotoğraf** saha hedefini bu bilgisayarda bile tutturabilmek için YKİ tasarımında:
> 1. Gemma 4 E4B'ye tam 720p kare yerine YOLO11 kutusu etrafından **384×384 veya 512×512 akıllı kırpılmış (ROI)** görüntü gönderilecektir.
> 2. Çıktı `max_tokens ≤ 120` ile sabit JSON alanlarına sınırlandırılacaktır.
> 3. Mümkünse daha küçük kuantizasyon (`Q4_K_M` / `Q4_0` / `IQ4_XS`) tercih edilmelidir.

---

## Adım 5 — Raspberry Pi 5 Tarafı (Raspberry Pi OS 64-bit) Kısa Hazırlık

Pi 5'i hazırlarken gerekecek temel paket ve ayarların özeti (detaylar Faz 4'te kurulum betiğine dönüştürülecektir):

1. **Sistem ve Derleyici Araçları**:
   ```bash
   sudo apt update && sudo apt install -y git cmake build-essential sqlite3 libsqlite3-dev python3-picamera2
   ```
2. **Python YOLO11 & MAVLink Ortamı**:
   - Halihazırda 64-bit Raspberry Pi OS'ta YOLO11n ile **40 FPS** ölçtüğünüz Python sanal ortamında `ultralytics`, `pymavlink`, `opencv-python-headless` paketlerinin hazır bulunduğunu doğrulayın.
3. **Pixhawk `TELEM2` UART Ayarı (`/boot/firmware/config.txt` ve `raspi-config`)**:
   - `sudo raspi-config` → `Interface Options` → `Serial Port` → Login shell: **No**, Serial hardware: **Yes**.
   - Donanım bağlantısı: Pixhawk `TELEM2 TX` ↔ Pi 5 `RX (GPIO15)`, Pixhawk `TELEM2 RX` ↔ Pi 5 `TX (GPIO14)`, `GND ↔ GND` (**5V pinini kesinlikle bağlamayın**).
4. **Pi Camera Module 3 Wide Odağı**:
   - Kod içinde mutlaka `AfMode=Manual`, `LensPosition=0.0` (sonsuz odak) ayarlanacaktır.

---

## Adım 6 — Windows Kurulum Doğrulama Kontrol Listesi

Adım 1, 2 ve 4 bittikten sonra **Developer PowerShell for VS 2022** içinde bu tek bloğu çalıştırarak her şeyin hazır olduğunu kontrol edebilirsiniz:

```powershell
Write-Host "=== C++ / Qt 6 / VLM Ortam Kontrolu ==="
foreach ($cmd in @("git", "cmake", "ninja", "cl", "python", "qmake", "windeployqt6")) {
    $found = Get-Command $cmd -ErrorAction SilentlyContinue
    if ($found) { "[OK]    $cmd -> $($found.Source)" }
    else        { "[EKSIK] $cmd" }
}
$llama = "<REPO_ROOT>\gcs_cpp\third_party\llama\llama-server.exe"
if (Test-Path $llama) { "[OK]    llama-server.exe bulundu" } else { "[BEKLIYOR] $llama" }
$ggufs = Get-ChildItem "<REPO_ROOT>\models\gemma4-e4b\*.gguf" -ErrorAction SilentlyContinue
if ($ggufs.Count -ge 2) { "[OK]    Gemma 4 E4B GGUF + mmproj bulundu ($($ggufs.Count) dosya)" }
else { "[BEKLIYOR] models\gemma4-e4b\ icinde model + mmproj GGUF bekleniyor" }
```
