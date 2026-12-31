# PX4 & Gazebo Harmonic — Rüzgarlı Havada 3 Dronlu Formasyon Geçişli GPS Simülasyonu

Bu çalışma, PX4 Autopilot (SITL) ve Gazebo Harmonic (`gz_x500`) ortamında **3 adet quadcopterin** birbirinin telemetri verisine erişerek rüzgarlı havada aralarındaki mesafeyi koruyup A noktasından B noktasına ilerlerken sırasıyla **Üçgen $\rightarrow$ Dikey (Üst Üste) $\rightarrow$ Yatay (Yan Yana)** formasyonlarına geçişini gerçekleştirir.

## Kullanılan Algoritmalar

1. **Paylaşımlı 3B Telemetri Veri Yolu (`DroneTelemetry`):**
   - 3 dron (`14540`, `14541`, `14542`) anlık `GLOBAL_POSITION_INT` verilerini 20 Hz ile ortak havuzda paylaşır.
2. **Stokastik Rüzgar Modeli (`Weibull + Ornstein-Uhlenbeck`):**
   - Ortalama rüzgar şiddeti **Weibull dağılımı** ($k=2.0$, $\lambda=5.5\text{ m/s}$) ile seçilir; zamanla değişen türbülans **Ornstein-Uhlenbeck** süreciyle üretilip `/world/default/wind` üzerinden Gazebo'ya canlı basılır.
3. **Rüzgar Telafili PI + Feedforward + 3B Yapay Potansiyel Alan (APF):**
   - Sanal lider hızı ileri besleme olarak eklenir; rüzgar sürüklemesini gidermek için anti-windup **integral (I)** terimi kullanılır.
   - Herhangi iki dron arası 3B mesafe $d_{\min} = 3.5\text{ m}$ altına inerse 3B itici potansiyel alan devreye girer.
4. **Çarpışmasız Çok Fazlı Geçiş (Hareket Halindeyken):**
   - **Faz 1:** Yatay **Üçgen** formasyonunda seyir ($z = 12\text{ m}$).
   - **Faz 2a $\rightarrow$ 2b:** Önce irtifa katmanlarına ayrılma ($17\text{ m}, 11.5\text{ m}, 6\text{ m}$), ardından hareket ederken **Dikey Üst Üste** hizalanma.
   - **Faz 3a $\rightarrow$ 3b:** Önce yatay eksende açılma ($-6\text{ m}, 0, +6\text{ m}$), ardından $z = 10\text{ m}$ seviyesinde **Yatay Yan Yana** formasyonuyla B noktasına varış ve paralel iniş.

## Çalıştırma (WSL2 Ubuntu 24.04)

```bash
chmod +x gorevi_baslat.sh uc_dron_ruzgar_formasyon.py
./gorevi_baslat.sh
```
