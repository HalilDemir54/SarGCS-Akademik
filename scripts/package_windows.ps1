<#
.SYNOPSIS
    Builds a self-contained, zero-install portable Windows x64 package for SarGcs.
.DESCRIPTION
    1. Configures and builds SarGcs (and optionally sar_mav_bridge) in Release mode (MSVC 2022 x64).
    2. Deploys all Qt 6 runtime DLLs & plugins (platforms, sqldrivers, imageformats, styles, tls) via windeployqt6.
    3. Copies App-Local MSVC 2022 CRT redistributable DLLs so target PCs need zero VC++ Redist install.
    4. Packages dist/SarGcs_Win64/ and dist/SarGcs_Win64.zip, then verifies isolated execution with a stripped PATH.
#>
[CmdletBinding()]
param(
    [string]$QtDir = "C:\Qt\6.8.3\msvc2022_64",
    [string]$BuildDir = "build_release",
    [string]$OutDir = "dist\SarGcs_Win64",
    [string]$ZipPath = "dist\SarGcs_Win64.zip",
    [switch]$IncludeBridge = $true,
    [switch]$SkipBuild = $false
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$FullBuildDir = Join-Path $RepoRoot $BuildDir
$FullOutDir = Join-Path $RepoRoot $OutDir
$FullZipPath = Join-Path $RepoRoot $ZipPath

$Vcvars = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if (-not (Test-Path $Vcvars)) {
    throw "vcvars64.bat not found at: $Vcvars"
}

$Windeployqt = Join-Path $QtDir "bin\windeployqt6.exe"
if (-not (Test-Path $Windeployqt)) {
    throw "windeployqt6.exe not found at: $Windeployqt"
}

# 1. Configure & build Release binaries
if (-not $SkipBuild) {
    Write-Host "=== [1/5] Release Derleme (MSVC 2022 x64 + Ninja) ===" -ForegroundColor Cyan

    $OfflineArgs = ""
    $DepsDir = Join-Path $RepoRoot "build\_deps"
    if (Test-Path $DepsDir) {
        $nlohmann = Join-Path $DepsDir "nlohmann_json-src"
        $mavlink = Join-Path $DepsDir "mavlink_c_v2-src"
        if ((Test-Path $nlohmann) -and (Test-Path $mavlink)) {
            $OfflineArgs = "-DFETCHCONTENT_FULLY_DISCONNECTED=ON -DFETCHCONTENT_SOURCE_DIR_NLOHMANN_JSON=`"$($nlohmann -replace '\\','/')`" -DFETCHCONTENT_SOURCE_DIR_MAVLINK_C_V2=`"$($mavlink -replace '\\','/')`""
        }
    }

    $QtPrefixCmake = $QtDir -replace '\\', '/'
    $Targets = if ($IncludeBridge) { "SarGcs sar_mav_bridge" } else { "SarGcs" }

    $Cmd = "`"$Vcvars`" > nul && cmake -S `"$RepoRoot`" -B `"$FullBuildDir`" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=`"$QtPrefixCmake`" -DSAR_BUILD_TESTS=OFF -DSAR_BUILD_GCS=ON -DSAR_BUILD_PI5_BRIDGE=ON $OfflineArgs && cmake --build `"$FullBuildDir`" --target $Targets"
    cmd /c $Cmd
    if ($LASTEXITCODE -ne 0) {
        throw "Release CMake configure/build failed with exit code $LASTEXITCODE"
    }
}

$SarGcsExe = Join-Path $FullBuildDir "gcs_cpp\SarGcs.exe"
if (-not (Test-Path $SarGcsExe)) {
    throw "Release SarGcs.exe not found at: $SarGcsExe"
}

# 2. Prepare clean output directory (preserve models/ folder so open handles or user *.gguf files are never disturbed)
Write-Host "=== [2/5] Tasinabilir Klasor Hazirlaniyor: $FullOutDir ===" -ForegroundColor Cyan
if (Test-Path $FullOutDir) {
    Get-ChildItem -Path $FullOutDir -Force | Where-Object { $_.Name -ne "models" } | ForEach-Object {
        Remove-Item -Recurse -Force $_.FullName
    }
}
New-Item -ItemType Directory -Path $FullOutDir -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $FullOutDir "data\map_tiles") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $FullOutDir "data\sessions") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $FullOutDir "data\captures") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $FullOutDir "models\gemma4-e4b") -Force | Out-Null

Copy-Item $SarGcsExe -Destination (Join-Path $FullOutDir "SarGcs.exe") -Force

if ($IncludeBridge) {
    $BridgeExe = Join-Path $FullBuildDir "companion_pi5\mavlink_bridge\sar_mav_bridge.exe"
    if (Test-Path $BridgeExe) {
        Copy-Item $BridgeExe -Destination (Join-Path $FullOutDir "sar_mav_bridge.exe") -Force
    }
}

# 3. Run windeployqt6 (--release)
Write-Host "=== [3/5] Qt 6 DLL & Eklentileri Kopyalaniyor (windeployqt6) ===" -ForegroundColor Cyan
$DeployCmd = "`"$Vcvars`" > nul && set `"PATH=$QtDir\bin;%PATH%`" && `"$Windeployqt`" --release --no-translations --no-system-d3d-compiler --no-opengl-sw --dir `"$FullOutDir`" `"$FullOutDir\SarGcs.exe`""
cmd /c $DeployCmd
if ($LASTEXITCODE -ne 0) {
    throw "windeployqt6 failed with exit code $LASTEXITCODE"
}

# 4. Copy App-Local MSVC 2022 CRT DLLs (zero VC++ Redist required on target PC)
Write-Host "=== [4/5] App-Local MSVC 2022 CRT DLL'leri Ekleniyor ===" -ForegroundColor Cyan
$RedistRoot = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Redist\MSVC"
$CrtDir = Get-ChildItem -Path $RedistRoot -Directory -ErrorAction SilentlyContinue |
    Sort-Object Name -Descending |
    ForEach-Object { Join-Path $_.FullName "x64\Microsoft.VC143.CRT" } |
    Where-Object { Test-Path $_ } |
    Select-Object -First 1

if (-not $CrtDir) {
    throw "Microsoft.VC143.CRT (x64) folder not found under $RedistRoot"
}

$CrtDlls = Get-ChildItem -Path $CrtDir -Filter "*.dll"
foreach ($dll in $CrtDlls) {
    Copy-Item $dll.FullName -Destination (Join-Path $FullOutDir $dll.Name) -Force
}
Write-Host "Kopyalanan CRT DLL sayisi: $($CrtDlls.Count) ($CrtDir)"

# Copy pre-cached offline tiles if present in workspace data/
$WorkspaceTiles = Join-Path $RepoRoot "data\map_tiles\tiles.sqlite"
if (Test-Path $WorkspaceTiles) {
    Copy-Item $WorkspaceTiles -Destination (Join-Path $FullOutDir "data\map_tiles\tiles.sqlite") -Force
    Write-Host "Hazir offline harita onbellegi kopyalandi: tiles.sqlite"
}

# Bundle llama-server runtime (runtime/llama/) if present in workspace
$LlamaSrcDir = Join-Path $RepoRoot "gcs_cpp\third_party\llama"
$LlamaSrcExe = Join-Path $LlamaSrcDir "llama-server.exe"
if (Test-Path $LlamaSrcExe) {
    $LlamaOutDir = Join-Path $FullOutDir "runtime\llama"
    New-Item -ItemType Directory -Path $LlamaOutDir -Force | Out-Null
    $LlamaFixedFiles = @(
        "llama-server.exe",
        "llama-server-impl.dll",
        "llama.dll",
        "llama-common.dll",
        "mtmd.dll",
        "libomp.dll"
    )
    $CopiedLlamaCount = 0
    foreach ($name in $LlamaFixedFiles) {
        $src = Join-Path $LlamaSrcDir $name
        if (Test-Path $src) {
            Copy-Item $src -Destination (Join-Path $LlamaOutDir $name) -Force
            $CopiedLlamaCount++
        }
    }
    $LlamaWildcards = Get-ChildItem -Path $LlamaSrcDir -File | Where-Object {
        $_.Name -like "ggml*.dll" -or $_.Name -like "LICENSE*"
    }
    foreach ($f in $LlamaWildcards) {
        Copy-Item $f.FullName -Destination (Join-Path $LlamaOutDir $f.Name) -Force
        $CopiedLlamaCount++
    }
    Write-Host "llama-server calisma ortami paketlendi: runtime\llama\ ($CopiedLlamaCount dosya)"
} else {
    Write-Host "UYARI: gcs_cpp\third_party\llama\llama-server.exe bulunamadi; runtime\llama\ eklenmedi." -ForegroundColor Yellow
}

# Bundle models/gemma4-e4b/ README and any *.gguf weights if present
$ModelSrcDir = Join-Path $RepoRoot "models\gemma4-e4b"
$ModelOutDir = Join-Path $FullOutDir "models\gemma4-e4b"
if (Test-Path $ModelSrcDir) {
    $ModelReadme = Join-Path $ModelSrcDir "BENI_OKU.txt"
    if (Test-Path $ModelReadme) {
        Copy-Item $ModelReadme -Destination (Join-Path $ModelOutDir "BENI_OKU.txt") -Force
    }
    $GgufFiles = @(Get-ChildItem -Path $ModelSrcDir -Filter "*.gguf" -File -ErrorAction SilentlyContinue)
    if ($GgufFiles.Count -gt 0) {
        foreach ($g in $GgufFiles) {
            Copy-Item $g.FullName -Destination (Join-Path $ModelOutDir $g.Name) -Force
        }
        Write-Host "Gemma 4 E4B GGUF dosyalari paketlendi: $($GgufFiles.Name -join ', ')"
    } else {
        Write-Host "Bilgi: models\gemma4-e4b\ icinde .gguf bulunmadi; klasor bos/B Plani hazir olarak birakildi."
    }
} else {
    Write-Host "Bilgi: Workspace models\gemma4-e4b\ bulunamadi; dagitimda bos klasor olusturuldu."
}

# Add short Turkish user guide
$ReadmeContent = @"
SAR-GCS — Arama ve Kurtarma Yer Kontrol İstasyonu (Taşınabilir Sürüm)
====================================================================================

KURULUM GEREKTİRMEZ (Windows 10/11 64-bit):
1. Bu klasörü ZIP'ten istediğiniz bir dizine çıkarın.
2. SarGcs.exe dosyasına çift tıklayın.
3. İlk açılışta Windows Güvenlik Duvarı ağ izni sorarsa "Özel ağlar — İzin ver" deyin
   (MAVLink UDP :14550 ve SAR TCP :14560 bağlantıları için gereklidir).

BAĞLANTI SEÇENEKLERİ:
- Wi-Fi / UDP : Varsayılan 0.0.0.0:14550 (Pi 5 veya Wi-Fi telemetri için)
- Micro-USB   : Pixhawk 2.4.8 USB ile takıldığında "Serial (Micro-USB)" -> Yenile -> COMx -> 115200
- TCP         : SITL veya TCP köprüler için 127.0.0.1:5760

VERİ KLASÖRÜ:
- Harita önbelleği, SQLite uçuş logları ve yakalanan SAR fotoğrafları bu klasör altındaki
  data/ dizinine kaydedilir. İnternetsiz kullanım için uçuş öncesi "Harita Alanı İndir" ile
  sahayı önbelleğe alıp "Offline Mod" düğmesini açabilirsiniz.

YEREL VLM (GEMMA 4 E4B):
- llama-server çalışma ortamı runtime/llama/ dizininde pakete dahildir; ek Ollama kurulumu gerekmez.
- Aynı Hugging Face Gemma 4 E4B reposundan indirilen 2 adet .gguf dosyasını (ana model + mmproj)
  models/gemma4-e4b/ klasörüne koyun.
- VLM varsayılan olarak KAPALI başlar (görev dışı testlerde RAM tüketmez). Kullanmak istediğinizde
  üst araç çubuğundaki "VLM: Kapalı" düğmesiyle açıp kapatabilirsiniz.
- Model dosyaları yoksa B Planı devreye girer; harita, telemetri, canlı kamera ve pinler kesintisiz çalışır.
"@
Set-Content -Path (Join-Path $FullOutDir "BENI_OKU.txt") -Value $ReadmeContent -Encoding UTF8

# Bundle 1-page turnkey field guide if present
$FieldGuideSrc = Join-Path $RepoRoot "docs\SAHA_TAK_CALISTIR.md"
if (Test-Path $FieldGuideSrc) {
    Copy-Item $FieldGuideSrc -Destination (Join-Path $FullOutDir "SAHA_REHBERI.txt") -Force
}

# Sanity checks: verify zero Debug DLLs and all critical plugins exist
$DebugDlls = Get-ChildItem -Path $FullOutDir -Recurse -Filter "*d.dll" | Where-Object {
    $_.Name -match '^(Qt6.*d|vcruntime140.*d|msvcp140.*d|ucrtbased)\.dll$'
}
if ($DebugDlls.Count -gt 0) {
    throw "Unexpected Debug DLLs found in Release package: $($DebugDlls.Name -join ', ')"
}

$RequiredFiles = @(
    "SarGcs.exe",
    "Qt6Core.dll",
    "Qt6Gui.dll",
    "Qt6Widgets.dll",
    "Qt6Network.dll",
    "Qt6Sql.dll",
    "Qt6SerialPort.dll",
    "vcruntime140.dll",
    "msvcp140.dll",
    "platforms\qwindows.dll",
    "sqldrivers\qsqlite.dll",
    "imageformats\qjpeg.dll"
)
foreach ($rel in $RequiredFiles) {
    if (-not (Test-Path (Join-Path $FullOutDir $rel))) {
        throw "Missing required portable file: $rel"
    }
}

# 5. Isolated clean-PATH smoke test (uses real qwindows.dll!) & ZIP creation
Write-Host "=== [5/5] Temiz PATH Izolasyon Testi & ZIP Paketleme ===" -ForegroundColor Cyan
$SmokeDataDir = Join-Path $env:TEMP ("sargcs_portable_smoke_" + [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $SmokeDataDir -Force | Out-Null
try {
    # Strip Qt/MSVC from PATH completely to simulate a clean PC; run real qwindows.dll with 15s timeout
    $PrevPath = $env:PATH
    $PrevQpa = $env:QT_QPA_PLATFORM
    try {
        $env:PATH = "C:\Windows\System32;C:\Windows"
        Remove-Item Env:QT_QPA_PLATFORM -ErrorAction SilentlyContinue
        $Proc = Start-Process -FilePath (Join-Path $FullOutDir "SarGcs.exe") `
                              -ArgumentList @("--data-dir", "`"$SmokeDataDir`"", "--smoke-exit") `
                              -WorkingDirectory $FullOutDir `
                              -PassThru
        if (-not $Proc.WaitForExit(15000)) {
            $Proc.Kill()
            throw "Isolated clean-PATH smoke test timed out after 15s!"
        }
        if ($Proc.ExitCode -ne 0) {
            throw "Isolated clean-PATH smoke test FAILED with exit code $($Proc.ExitCode)"
        }
        Write-Host "[OK] Temiz PATH izolasyon testi gecti (gercek qwindows.dll, SarGcs.exe --smoke-exit = 0)" -ForegroundColor Green

        $OutLlamaExe = Join-Path $FullOutDir "runtime\llama\llama-server.exe"
        if (Test-Path $OutLlamaExe) {
            $LlamaProc = Start-Process -FilePath $OutLlamaExe `
                                       -ArgumentList @("--version") `
                                       -WorkingDirectory (Split-Path $OutLlamaExe -Parent) `
                                       -NoNewWindow -PassThru
            $null = $LlamaProc.Handle
            if (-not $LlamaProc.WaitForExit(10000)) {
                $LlamaProc.Kill()
                throw "Isolated clean-PATH llama-server.exe --version timed out after 10s!"
            }
            $LlamaProc.WaitForExit()
            if ($LlamaProc.ExitCode -ne 0) {
                throw "Isolated clean-PATH llama-server.exe --version FAILED with exit code $($LlamaProc.ExitCode)"
            }
            Write-Host "[OK] Temiz PATH llama-server.exe testi gecti (--version = 0)" -ForegroundColor Green
        }
    } finally {
        $env:PATH = $PrevPath
        if ($null -ne $PrevQpa) { $env:QT_QPA_PLATFORM = $PrevQpa }
    }
} finally {
    Remove-Item -Recurse -Force $SmokeDataDir -ErrorAction SilentlyContinue
}

if (Test-Path $FullZipPath) {
    Remove-Item -Force $FullZipPath
}
$LargeFiles = @(Get-ChildItem -Path $FullOutDir -Recurse -File | Where-Object { $_.Length -gt 1.5GB })
if ($LargeFiles.Count -gt 0) {
    Write-Host "Buyuk dosya tespit edildi (>1.5 GB); tar.exe ile ZIP olusturuluyor..."
    & tar.exe -a -c -f "$FullZipPath" -C (Split-Path $FullOutDir -Parent) (Split-Path $FullOutDir -Leaf)
    if ($LASTEXITCODE -ne 0) {
        throw "tar.exe ZIP creation failed with exit code $LASTEXITCODE"
    }
} else {
    Compress-Archive -Path $FullOutDir -DestinationPath $FullZipPath -CompressionLevel Optimal
}

$ZipSizeMb = [math]::Round((Get-Item $FullZipPath).Length / 1MB, 2)
$FolderSizeMb = [math]::Round(((Get-ChildItem -Path $FullOutDir -Recurse -File | Measure-Object -Property Length -Sum).Sum) / 1MB, 2)
Write-Host "=== TAMAMLANDI ===" -ForegroundColor Green
Write-Host "Klasor : $FullOutDir ($FolderSizeMb MB)"
Write-Host "ZIP    : $FullZipPath ($ZipSizeMb MB)"
