# PX4 & Gazebo Harmonic — GPS Tabanlı A -> B Otonom Quadcopter Simülasyonu

Bu çalışma, PX4 Autopilot (SITL) ve Gazebo Harmonic (`gz_x500`) ortamında bir quadcopterin **A noktasından B noktasına gerçek zamanlı GPS (`GLOBAL_POSITION_INT`) verileriyle otonom uçup iniş yapmasını** göstermektedir.

## Kullanılan Algoritmalar

1. **Haversine Mesafe & İleri Kerteriz (Bearing) Hesabı:**
   - Mevcut GPS koordinatı (`lat`, `lon`) ile hedef B noktası arasındaki küresel mesafe ve kuzey referanslı yön açısı ($\psi$) her kontrol döngüsünde (20 Hz) hesaplanır.
2. **WGS84 $\rightarrow$ Lokal NED Projeksiyonu:**
   - Metre cinsinden verilen Kuzey/Doğu ofsetleri ($\Delta N, \Delta E$) Dünya yarıçapı $R = 6\,371\,000\text{ m}$ üzerinden hedef enlem/boylama dönüştürülür.
3. **Trapezoidal + Kareköklü Frenleme Hız Profili (Kapalı Döngü GPS Takibi):**
   - $v_{\text{cmd}} = \min\big(v_{\max},\ v_{\text{rampa}}(t),\ \sqrt{2 \cdot a_{\text{fren}} \cdot d},\ k_p \cdot d\big)$
   - İvmelenme rampası ile kalkışta ani eğim önlenir; $\sqrt{2 a d}$ frenleme eğrisi ile hedefe yaklaşırken savrulma (overshoot) olmadan sıfır hızda durulur.
   - Araç burnu (`yaw`) sürekli hedef kerterizine hizalanır; irtifa P-kontrolcüsü ile korunur.
4. **MAVLink Offboard Durum Makinesi:**
   `GPS Kilidi -> Setpoint Ön Akışı -> OFFBOARD & ARM -> Dikey Kalkış -> A->B GPS Seyri -> 2 sn Hover -> Otonom İniş (LAND) & Disarm`.

## Dosya Yapısı

- `iha_gps_gorev.py`: MAVLink Offboard GPS kontrolcüsü ve otonom görev betiği.
- `gorevi_baslat.sh`: PX4 + Gazebo (`gz_x500`) ve Python görevini tek komutta başlatan betik.
- `requirements.txt`: Python bağımlılığı (`pymavlink`).

## Kurulum ve Çalıştırma (WSL2 Ubuntu 24.04)

1. Gereksinimlerin kurulu olduğundan emin olun:
   ```bash
   pip install -r requirements.txt
   ```
2. Betiği çalıştırılabilir yapın ve başlatın:
   ```bash
   chmod +x gorevi_baslat.sh iha_gps_gorev.py
   ./gorevi_baslat.sh
   ```
   *(Not: `gorevi_baslat.sh` varsayılan olarak `~/PX4-Autopilot` dizinini ve kendi bulunduğu klasördeki `iha_gps_gorev.py` dosyasını kullanır.)*

### Opsiyonel Hedef Parametreleri
- Metre cinsinden B noktası (ör. 80 m Kuzey, 40 m Doğu, 15 m irtifa):
  ```bash
  ./gorevi_baslat.sh --north 80 --east 40 --alt 15
  ```
- Doğrudan GPS enlem/boylam ile B noktası:
  ```bash
  ./gorevi_baslat.sh --lat 47.398500 --lon 8.546800 --alt 12
  ```
