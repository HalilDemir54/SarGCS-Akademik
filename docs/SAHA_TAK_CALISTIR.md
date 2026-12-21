# SAR-İHA Tak-Çalıştır Saha Rehberi (SAR İHA)

Bu rehber, son kullanıcının hiçbir ayar düşünmeden sistemi **router**, **eski telefon (4.5G + Tailscale)** veya **RF telemetri modülü** ile çalıştırması için hazırlanmıştır.

---

## 1. Standart Sabit Ağ Kimlikleri

| Bileşen | Değer |
|---|---|
| **Pi 5 Hostname (mDNS)** | `sar-pi5` (`sar-pi5.local`) |
| **Router 5 GHz Wi-Fi (Öncelik 1)** | SSID: **`SAR-DRONE-5G`** / Şifre: **`SarDrone2026!`** |
| **Telefon Hotspot (Öncelik 2)** | SSID: **`SAR-DRONE-NET`** / Şifre: **`SarDrone2026!`** |
| **USB Tethering** | Ayar gerekmez (`usb0` otomatik DHCP) |
| **Standart Router YKİ Laptop IP** | `192.168.1.100` (Ethernet üzerinden sabit IP önerilir) |
| **Canlı Kamera (Varsayılan)** | `http://sar-pi5.local:8080/stream.mjpg` |
| **Yayın Durumu / Anlık Ayar** | `http://sar-pi5.local:8080/status` ve `/config?fps=25&quality=75&adaptive=1` |

> **Güvenlik Kuralı:** Manuel kumanda (**Flysky i6**) her zaman doğrudan **Pixhawk 2.4.8** alıcısına bağlı kalır. Wi-Fi/4.5G kopsa bile kumanda ve ArduCopter `RTL` failsafe devrededir.

---

## 2. Tek Seferlik Pi 5 Kurulumu (1 Komut)

Pi 5 üzerinde proje klasörüne girip tek komutu çalıştırın:

```bash
# Micro-USB ile Pixhawk bağlıysa (varsayılan):
sudo bash companion_pi5/setup_pi5_turnkey.sh --install-tailscale

# TELEM2 UART ile bağlıysa:
sudo bash companion_pi5/setup_pi5_turnkey.sh --fc-mode uart --install-tailscale

# Tailscale YKİ IP'si belliyse (100.x.y.z):
sudo bash companion_pi5/setup_pi5_turnkey.sh --tailscale-gcs 100.64.0.10
```

`--install-tailscale` kullandıysanız kurulumdan sonra bir kez:
```bash
sudo tailscale up
```

> **TELEM2 UART Donanım Uyarısı:** Pixhawk `TELEM2` 6-pin soketinden Pi 5 GPIO'ya **yalnızca `TX`, `RX`, `GND`** bağlanır. **`+5V` (Pin 1) kesinlikle boş bırakılır.**

---

## 3. Günlük Kullanım Senaryoları

### Mod A — Kendi Router'ınız (Kampüs / En Düşük Gecikme)
1. Router Wi-Fi adını **`SAR-DRONE-5G`**, şifresini **`SarDrone2026!`** yapın. Laptopunuzu **Ethernet** ile router'a bağlayın (sabit IP: `192.168.1.100`).
2. Drone'a ve Pi 5'e güç verin — Pi 5 router'ı otomatik görüp bağlanır.
3. **`SarGcs.exe`** açın → **UDP `0.0.0.0:14550` → Bağlan** → Sağ panelden **Canlı Kamera → İzle**.

### Mod B — Eski Telefon + 4.5G + Tailscale (Uzun Menzil / Routersız)
1. Eski telefonda **ya** hotspot adını **`SAR-DRONE-NET`**, şifresini **`SarDrone2026!`** yapın, **ya da** telefonu USB kablo ile Pi 5'e takıp **USB İnternet Paylaşımı** açın (USB daha stabildir).
2. Hem Pi 5'te hem Windows YKİ laptopta Tailscale açık olsun (Tailscale IP'sini bir kez `--tailscale-gcs 100.x.y.z` ile tanımlayın).
3. **`SarGcs.exe`** açın → **UDP `0.0.0.0:14550` → Bağlan** → Canlı Kamera kutusuna `http://<PI5_TAILSCALE_IP>:8080/stream.mjpg` yazıp **İzle** deyin.
   - *Not:* Telefonu **M8N GPS ve pusuladan uzak** (alt gövdeye yakın) konumlandırın; uçuş öncesi uydu/HDOP ve pusula sapmasını kontrol edin.

### Mod C — İleride RF Telemetri Modülü (SiK / LoRa)
RF modülünü Pi 5 USB'ye takıp kurulum scriptini ek parametreyle yeniden çalıştırın:
```bash
sudo bash companion_pi5/setup_pi5_turnkey.sh --rf-uri serial:///dev/ttyUSB0:57600
```
Telemetri ve komutlar Wi-Fi/4.5G ile aynı anda RF üzerinden de çift yönlü akar.

---

## 4. Uçuş Öncesi 30 Saniyelik Kontrol Listesi

- [ ] **Flysky i6** kumanda açık ve Pixhawk'ta `STABILIZE`/`LOITER` tepkisi normal.
- [ ] **`SarGcs.exe`** bağlı; üst failsafe şeridinde kritik hata yok (GPS 3D Fix, HDOP düşük, pil voltajı uygun).
- [ ] Telefon 4.5G kullanılıyorsa **pusula yönü ve uydu sayısı** parazitsiz.
- [ ] **Canlı Kamera** akıyor (`720p`, adaptif FPS açık — hat yavaşlarsa otomatik düşürür).
- [ ] **Yerel VLM (Gemma 4 E4B)**: Görev dışı testlerde **`VLM: Kapalı`** bırakın (RAM tasarrufu); hedef betimleme gerektiğinde üst araç çubuğundan açın.
- [ ] Wi-Fi/4.5G kopsa bile tespitler Pi 5 SQLite kuyruğunda birikir; bağlantı dönünce otomatik YKİ'ye aktarılır.
