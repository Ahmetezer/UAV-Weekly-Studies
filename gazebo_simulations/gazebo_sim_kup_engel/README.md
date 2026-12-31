# Tek dronla rüzgâr altında küp engelin üstünden geçiş

**Durum:** Kod hazırlandı. Bu oturumda WSL `E_ACCESSDENIED` verdiği için Gazebo uçuşu çalıştırılıp doğrulanamadı. Sayısal uçuş sonucu henüz yoktur.

## Başlatma

Windows'ta `Baslat.cmd` dosyasına çift tıklayın. Ubuntu dağıtım adı `Ubuntu-24.04`, mevcut PX4 dizini `~/PX4-Autopilot` varsayılır. Mevcut PX4/Gazebo simülasyonu kapanır; bu senaryo tek dronla açılır. Yeni paket kurulumu yapılmaz ve PX4 kaynak dosyaları değiştirilmez. Derlenmiş PX4, Gazebo Harmonic ve Ubuntu'nun `python3` ortamında `pymavlink` gereklidir.

Terminalden alternatif: bu klasörde `bash gorevi_baslat.sh`.

## Görev

| Aşama | Doğu (m) | Kuzey (m) | Yükseklik (m) |
|---|---:|---:|---:|
| Kalkış | 0 | 0 | 3 |
| Küpe yaklaşma | 15 | 0 | 3 |
| Engel öncesi yükselme | 15 | 0 | 8 |
| Küpün üstünden geçiş | 25 | 0 | 8 |
| Küpten uzaklaşma | 35 | 0 | 8 |
| Alçalma | 35 | 0 | 3 |
| Hedefe varış ve iniş | 50 | 0 | 3 → 0 |

Küp 5 × 5 × 5 m; merkezi ENU (25, 0, 2.5) m. Her geçiş noktası konum hatası 0.45 m ve hız 0.35 m/s sınırlarında 1.5 s tutulduktan sonra sonraki aşamaya geçilir. Yatay hız en fazla 2 m/s, dikey hız en fazla 1 m/s.

## Rüzgâr ve kontrol

- Tohum 42 ile tekrar üretilebilir Ornstein–Uhlenbeck süreci. Ortalama ENU rüzgârı (3.5, 1.0, 0) m/s; yatay büyüklük üst sınırı 6 m/s, dikey bileşen ±0.35 m/s.
- `gz-sim-wind-effects-system` ve model kopyasındaki `enable_wind=true` ile fizik kuvveti yapılandırılır. Kuvvet ölçeği 0.1; kalibre edilmiş aerodinamik model değildir.
- WindEffects komut topic'inde abone görülmeden uçuş başlamaz. Topic yayınının başarılı olması, kuvvet etkisinin deneysel doğrulaması anlamına gelmez.
- Rüzgâr yayını ayrı iş parçacığında; MAVLink Offboard akışı yaklaşık 20 Hz. Konum PI kontrolü yerel EKF telemetrisini kullanır. Telemetri/mod kaybı ve aşama zaman aşımı hata üretir.
- Başlangıçta rüzgâr sıfırdır; motorlar arm edildikten sonra değişken rüzgâr uygulanır.

## Doğrulama ve kayıtlar

`python3 senaryo.py --kontrol` yalnızca planlanan rotanın geometrik açıklığını sınar; Gazebo uçuşu değildir. Planlanan en küçük açıklık, 0.5 m küresel araç zarfı varsayımıyla 2.5 m'dir.

`kayitlar/<tarih_saat>/` altında `ucus.csv`, `ruzgar_komutlari.csv`, `ruzgar_topic_bilgisi.txt`, `sonuc.json` üretilir. Ana başlatma günlükleri `kayitlar/` altındadır. Tamamlanma, tüm aşamaların bitmesi ve PX4 disarm telemetrisiyle belirlenir. Başarısız uçuş başarılı olarak raporlanmaz.

Ölçülen açıklık EKF yerel konumu ve bilinen küp geometrisinden hesaplanan bir **tahmindir**; Gazebo temas sensörü/gerçek mesh mesafesi ölçümü değildir. Hata halinde AUTO.LOITER istenir; kabulü garanti edilmez, PX4'ün mevcut failsafe ayarları geçerlidir. Engel üstündeyken otomatik LAND gönderilmez.

Engel konumu önceden bilinmektedir; LiDAR, kamera, engel keşfi ve çevrimiçi rota planlama yoktur. Rüzgâr uzayda uniformdur; küp çevresinde akış, girdap, wake veya CFD modellenmez. Paket yalnızca PX4 SITL içindir.

Kaynaklar:
- https://docs.px4.io/main/en/sim_gazebo_gz/
- https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1WindEffects.html
