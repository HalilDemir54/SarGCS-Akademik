#!/usr/bin/env bash
# SAR-Pi5 Tak-Calistir (Turnkey) Kurulum Scripti — Raspberry Pi OS 64-bit
# Kullanim:
#   sudo bash companion_pi5/setup_pi5_turnkey.sh \
#     [--fc-mode usb|uart] \
#     [--lan-gcs 192.168.1.100] \
#     [--tailscale-gcs 100.64.0.10] \
#     [--rf-uri serial:///dev/ttyUSB0:57600] \
#     [--router-ssid SAR-DRONE-5G] \
#     [--phone-ssid SAR-DRONE-NET] \
#     [--wifi-pass SarDrone2026!] \
#     [--install-tailscale]
set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  echo "[HATA] Lutfen root/sudo ile calistirin: sudo bash $0" >&2
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
TARGET_USER="${SUDO_USER:-pi}"
if ! id "${TARGET_USER}" >/dev/null 2>&1; then
  TARGET_USER="pi"
fi

HOSTNAME_TARGET="sar-pi5"
FC_MODE="usb"
LAN_GCS="192.168.1.100"
TAILSCALE_GCS=""
RF_URI=""
ROUTER_SSID="SAR-DRONE-5G"
PHONE_SSID="SAR-DRONE-NET"
WIFI_PASS="SarDrone2026!"
INSTALL_TAILSCALE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --fc-mode)
      FC_MODE="${2:-}"
      shift 2
      ;;
    --lan-gcs)
      LAN_GCS="${2:-}"
      shift 2
      ;;
    --tailscale-gcs)
      TAILSCALE_GCS="${2:-}"
      shift 2
      ;;
    --rf-uri)
      RF_URI="${2:-}"
      shift 2
      ;;
    --router-ssid)
      ROUTER_SSID="${2:-}"
      shift 2
      ;;
    --phone-ssid)
      PHONE_SSID="${2:-}"
      shift 2
      ;;
    --wifi-pass)
      WIFI_PASS="${2:-}"
      shift 2
      ;;
    --install-tailscale)
      INSTALL_TAILSCALE=1
      shift
      ;;
    -h|--help)
      sed -n '2,12p' "$0"
      exit 0
      ;;
    *)
      echo "[HATA] Bilinmeyen parametre: $1" >&2
      exit 2
      ;;
  esac
done

case "${FC_MODE}" in
  usb)
    FC_URI="serial://auto:115200"
    ;;
  uart)
    FC_URI="serial:///dev/ttyAMA0:921600"
    ;;
  *)
    echo "[HATA] --fc-mode sadece 'usb' veya 'uart' olabilir (girilen: ${FC_MODE})" >&2
    exit 2
    ;;
esac

echo "=== [1/7] Hostname, mDNS ve Kullanici Yetkileri ==="
hostnamectl set-hostname "${HOSTNAME_TARGET}" || true
usermod -aG dialout,video "${TARGET_USER}" || true

echo "=== [2/7] Sistem Paketleri Kuruluyor ==="
apt-get update -y
apt-get install -y --no-install-recommends \
  cmake ninja-build g++ git python3-venv python3-pip \
  python3-picamera2 avahi-daemon network-manager curl

systemctl enable --now avahi-daemon || true

echo "=== [3/7] Sabit Wi-Fi Profilleri Ayarlaniyor (NetworkManager) ==="
if command -v nmcli >/dev/null 2>&1; then
  nmcli connection delete sar-router >/dev/null 2>&1 || true
  nmcli connection delete sar-phone >/dev/null 2>&1 || true

  # Oncelik 1 (100): Kendi 5 GHz Router Agi
  nmcli connection add type wifi ifname wlan0 con-name sar-router \
    ssid "${ROUTER_SSID}" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "${WIFI_PASS}" \
    connection.autoconnect yes connection.autoconnect-priority 100

  # Oncelik 2 (80): Eski Telefon 4.5G Hotspot
  nmcli connection add type wifi ifname wlan0 con-name sar-phone \
    ssid "${PHONE_SSID}" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "${WIFI_PASS}" \
    connection.autoconnect yes connection.autoconnect-priority 80

  echo "[OK] Wi-Fi profilleri eklendi: ${ROUTER_SSID} (oncelik 100), ${PHONE_SSID} (oncelik 80)"
else
  echo "[UYARI] nmcli bulunamadi; Wi-Fi profilleri atlandi."
fi

if [[ "${INSTALL_TAILSCALE}" -eq 1 ]]; then
  echo "=== [3b] Tailscale Kuruluyor ==="
  curl -fsSL https://tailscale.com/install.sh | sh
  echo "[BILGI] Tek seferlik giris icin kurulum sonunda 'sudo tailscale up' calistirin."
fi

echo "=== [4/7] sar_mav_bridge (C++20 Headless) Derleniyor ==="
BUILD_DIR="${REPO_DIR}/build_pi5"
cmake -S "${REPO_DIR}" -B "${BUILD_DIR}" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DSAR_BUILD_GCS=OFF \
  -DSAR_BUILD_PI5_BRIDGE=ON \
  -DSAR_BUILD_TESTS=OFF
cmake --build "${BUILD_DIR}" --target sar_mav_bridge
install -m 0755 "${BUILD_DIR}/companion_pi5/mavlink_bridge/sar_mav_bridge" /usr/local/bin/sar_mav_bridge

echo "=== [5/7] /etc/sar-mav-bridge/bridge.json Olusturuluyor ==="
mkdir -p /etc/sar-mav-bridge
python3 - "${FC_URI}" "${LAN_GCS}" "${TAILSCALE_GCS}" "${RF_URI}" <<'PY'
import json
import sys

fc_uri, lan_gcs, ts_gcs, rf_uri = sys.argv[1:5]
extra_out = []
if ts_gcs.strip():
    extra_out.append(f"udp://{ts_gcs.strip()}:14550")
extra_out.append("udp-listen://0.0.0.0:14555")
if rf_uri.strip():
    extra_out.append(rf_uri.strip())

cfg = {
    "fc_uri": fc_uri,
    "gcs_uri": f"udp://{lan_gcs.strip()}:14550",
    "vision_uri": "udp://127.0.0.1:14540",
    "extra_out_uris": extra_out,
    "vision_read_only": True,
    "rpc_bind_host": "127.0.0.1",
    "rpc_port": 14542,
    "companion_sysid": 42,
    "companion_compid": 191,
    "enable_companion_heartbeat": True,
    "vehicle_watchdog_ms": 3000,
    "telemetry_max_staleness_ms": 500,
    "duration_ms": 0,
    "verbose": False,
}
with open("/etc/sar-mav-bridge/bridge.json", "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=2, ensure_ascii=False)
    f.write("\n")
PY

echo "=== [6/7] Python Vision Servisi ve /etc/sar-vision/sar_vision.json ==="
VISION_DIR="${REPO_DIR}/companion_pi5/vision_service"
VENV_DIR="${VISION_DIR}/.venv"
mkdir -p /etc/sar-vision /var/lib/sar-vision
chown -R "${TARGET_USER}:${TARGET_USER}" /var/lib/sar-vision

if [[ ! -d "${VENV_DIR}" ]]; then
  sudo -u "${TARGET_USER}" python3 -m venv --system-site-packages "${VENV_DIR}"
fi
sudo -u "${TARGET_USER}" "${VENV_DIR}/bin/pip" install --upgrade pip
sudo -u "${TARGET_USER}" "${VENV_DIR}/bin/pip" install -r "${VISION_DIR}/requirements.txt"

python3 - "${LAN_GCS}" "${TAILSCALE_GCS}" <<'PY'
import json
import sys

lan_gcs, ts_gcs = sys.argv[1:3]
hosts = [lan_gcs.strip()]
if ts_gcs.strip() and ts_gcs.strip() not in hosts:
    hosts.append(ts_gcs.strip())

cfg = {
    "gcs_host": hosts[0],
    "gcs_hosts": hosts,
    "gcs_port": 14560,
    "mavlink_udp_host": "127.0.0.1",
    "mavlink_udp_port": 14540,
    "db_path": "/var/lib/sar-vision/pi5_vision_queue.sqlite",
    "camera_backend": "picamera2",
    "camera_source": 0,
    "width": 1280,
    "height": 720,
    "hfov_deg": 102.0,
    "vfov_deg": 67.0,
    "jpeg_quality": 82,
    "detector_backend": "yolo11",
    "model_name": "yolo11n.pt",
    "conf_threshold": 0.45,
    "min_consecutive_frames": 3,
    "dedup_radius_m": 5.0,
    "geo_mode": "attitude_compensated",
    "mjpeg_enabled": True,
    "mjpeg_port": 8080,
    "mjpeg_max_fps": 25.0,
    "mjpeg_min_fps": 6.0,
    "mjpeg_jpeg_quality": 75,
    "mjpeg_min_quality": 45,
    "mjpeg_adaptive": True,
    "camera_mount": {
        "pitch_deg": -75.0,
        "roll_deg": 0.0,
        "yaw_deg": 0.0,
        "frame": "body_fixed",
    },
    "fallback_pose": {
        "lat_deg": 40.905125,
        "lon_deg": 29.277744,
        "rel_alt_m": 25.0,
        "yaw_deg": 0.0,
    },
}
with open("/etc/sar-vision/sar_vision.json", "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=2, ensure_ascii=False)
    f.write("\n")
PY

echo "=== [7/7] systemd Servisleri Etkinlestiriliyor ==="
install -m 0644 "${REPO_DIR}/companion_pi5/mavlink_bridge/deploy/sar-mav-bridge.service" \
  /etc/systemd/system/sar-mav-bridge.service

cat >/etc/systemd/system/sar-vision.service <<UNIT
[Unit]
Description=SAR-Pi5 Vision, YOLO11 Geolocation and Store-and-Forward Service
After=network-online.target sar-mav-bridge.service
Wants=network-online.target

[Service]
Type=simple
User=${TARGET_USER}
WorkingDirectory=${VISION_DIR}
ExecStart=${VENV_DIR}/bin/python -m sar_vision.main --config /etc/sar-vision/sar_vision.json
Restart=always
RestartSec=3
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
UNIT

systemctl daemon-reload
systemctl enable --now sar-mav-bridge.service
systemctl enable --now sar-vision.service

cat <<SUMMARY

================================================================
SAR-Pi5 TAK-CALISTIR KURULUMU TAMAMLANDI
================================================================
Hostname / mDNS : ${HOSTNAME_TARGET} (${HOSTNAME_TARGET}.local)
Router Wi-Fi    : SSID='${ROUTER_SSID}'  Sifre='${WIFI_PASS}' (oncelik 100)
Telefon Hotspot : SSID='${PHONE_SSID}'  Sifre='${WIFI_PASS}' (oncelik 80)
USB Tethering   : Tak-calistir (otomatik usb0 DHCP)
Pixhawk Modu    : ${FC_MODE} (${FC_URI})
LAN YKI IP      : ${LAN_GCS}
Tailscale YKI   : ${TAILSCALE_GCS:-"(girilmedi — eklemek icin --tailscale-gcs 100.x.y.z)"}
RF Seri URI     : ${RF_URI:-"(yok — ileride --rf-uri serial:///dev/ttyUSB0:57600)"}
Canli Kamera    : http://${HOSTNAME_TARGET}.local:8080/stream.mjpg
Durum JSON      : http://${HOSTNAME_TARGET}.local:8080/status

Kontrol Komutlari:
  systemctl status sar-mav-bridge sar-vision
  journalctl -u sar-mav-bridge -u sar-vision -f
  curl http://${HOSTNAME_TARGET}.local:8080/status
SUMMARY
