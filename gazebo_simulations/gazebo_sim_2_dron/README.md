# PX4 & Gazebo Harmonic — İki Dronlu Telemetri Paylaşımlı GPS A -> B Formasyon Simülasyonu

Bu proje, PX4 Autopilot (SITL) ve Gazebo Harmonic (`gz_x500`) üzerinde **2 adet quadcopterin** birbirinin telemetri verisine erişerek **belirli bir mesafe aralığını ($4.0\text{ m} \le d_{12} \le 8.0\text{ m}$, hedef $6.0\text{ m}$) koruyup A noktasından B noktasına otonom uçuş ve iniş yapmasını** gerçekleştirir.

## Kullanılan Algoritmalar

1. **Paylaşımlı Telemetri Veri Yolu (`DroneTelemetry`):**
   - Dron 1 (`udpin:0.0.0.0:14540`, `sysid=1`) ve Dron 2 (`udpin:0.0.0.0:14541`, `sysid=2`) anlık `GLOBAL_POSITION_INT` verilerini (`lat`, `lon`, `relative_alt`, `vx`, `vy`, `vz`) 20 Hz ile ortak havuzda paylaşır.
   - İki dron da birbirinin konum ve hız verisini gerçek zamanlı okur.
2. **Haversine Mesafe & Kerteriz (Bearing):**
   - Küresel Dünya modeli ($R = 6\,371\,000\text{ m}$) üzerinden anlık GPS mesafesi ve kerteriz hesaplanır.
3. **Lider Kontrolcüsü (Trapezoidal Frenleme + Telemetri Hız Modülasyonu):**
   - $v_{\text{cmd}} = \min\big(v_{\max},\ v_{\text{rampa}}(t),\ \sqrt{2 \cdot a_{\text{fren}} \cdot d},\ 1.4 \cdot d\big)$
   - İki dron arası mesafe $d_{\max}$ sınırına yaklaşırsa Lider telemetriden bunu algılayıp hızını kısarak takipçiyi bekler.
4. **Takipçi Kontrolcüsü (Lider-Takipçi + Feedforward + Yapay Potansiyel Alan / APF):**
   - $\vec{v}_{\text{takip}} = \vec{v}_{\text{lider}} + k_p \cdot \vec{e}_{\text{formasyon}}$
   - $d_{12} < d_{\min}$ durumunda çarpışma önleyici itici potansiyel alan ($\vec{v}_{\text{rep}} \propto \frac{1}{d_{12}} - \frac{1}{d_{\min}}$) devreye girer.

## Dosya Yapısı

- `iki_dron_gps_gorev.py`: İki dronlu telemetri paylaşımlı MAVLink Offboard formasyon kontrolcüsü.
- `gorevi_baslat.sh`: İki adet `gz_x500` örneğini (`-i 0` ve `-i 1`) ve Python görevini başlatan betik.
- `requirements.txt`: Python bağımlılığı (`pymavlink`).

## Çalıştırma (WSL2 Ubuntu 24.04)

```bash
chmod +x gorevi_baslat.sh iki_dron_gps_gorev.py
./gorevi_baslat.sh
```

### Opsiyonel Parametreler
```bash
./gorevi_baslat.sh --north 70 --east 50 --alt 12 --dref 6 --dmin 4 --dmax 8
```
