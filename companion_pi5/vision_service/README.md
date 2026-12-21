# SAR-Pi5 Vision & Store-and-Forward Servisi (`sar_vision`)

Raspberry Pi 5 (Raspberry Pi OS 64-bit) üzerinde koşan **Picamera2 (manuel sonsuz odak) + Ultralytics YOLO11 + MAVLink poz eşleme + 2-eksen WGS84 konumlandırma + 5 m dedup + SQLite Store-and-Forward + TCP `:14560` SAR1 istemcisi**.

## Hızlı Kurulum (Raspberry Pi 5 — 64-bit)

```bash
sudo apt update && sudo apt install -y python3-picamera2 python3-venv
cd ~/drone/companion_pi5/vision_service
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Çalıştırma

```bash
# Gerçek Pi 5 + Picamera2 + YOLO11n:
python -m sar_vision.main --config config/sar_vision.json --gcs-host <YKI_IP>

# Donanımsız masaüstü / simülasyon testi:
python -m sar_vision.main --camera mock --detector mock --gcs-host 127.0.0.1
```

## Systemd Otomatik Başlatma (Pi 5)

```bash
sudo cp deploy/sar-vision.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now sar-vision.service
```

## Testler

```bash
python -m unittest discover -s tests -v
```
