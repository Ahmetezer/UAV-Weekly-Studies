# Rüzgârlı havada tek dronla yumuşak iniş

PX4 SITL ve Gazebo Harmonic ortamında bir x500 quadcopterin kalkış, rüzgâr altında konum tutma, yavaşlayan alçalma ve iniş görevini çalıştırır. Yerel Python kontrolcüsü MAVLink telemetrisini okuyup Offboard hız setpoint'leri gönderir.

**Doğrulama durumu:** Bu paketin kontrol/test sonuçları Gazebo uçuş sonucu değildir. Bu oturumda WSL erişimi engellendiği için canlı Gazebo uçuşu doğrulanmamıştır. Ölçülmüş uçuş sonucu ancak senaryo çalıştırıldıktan sonra `kayitlar` dizininde oluşur.

## Senaryo

1. Gazebo'da mavi, 4 × 4 m iniş alanı ve tek dron açılır.
2. Görüntüyü izlemek için 8 saniye beklenir; ardından Offboard ve ARM doğrulanır.
3. Dron başlangıç noktasının üstünde 8 m irtifaya çıkar.
4. Rüzgâr altında 8 saniye konum tutar.
5. Yere yaklaştıkça alçalma hız komutunu azaltır.
6. Önceden havalandığı doğrulanan dron için PX4 `ON_GROUND` bilgisi, düşük irtifa ve düşük düşey hız birlikte doğrulanır. Normal DISARM komutu istenir; motorsuz durum heartbeat üzerinden doğrulanır.
7. Sonuç kaydedilir. Gazebo, terminalde Enter'a basılana kadar açık kalır.

## Başlatma

Gerekli mevcut kurulum: Windows WSL2, `Ubuntu-24.04`, `~/PX4-Autopilot`, derlenmiş `build/px4_sitl_default/bin/px4`, Gazebo Harmonic ve Ubuntu'nun `python3` ortamında `pymavlink`.

**Windows:** Bu klasörde `Baslat.cmd` dosyasına çift tıklayın. Paket başka klasöre taşınabilir; başlatıcı kendi konumunu kullanır. Dosya ve açıklamalarda Türkçe karakter/boşluk bulunması desteklenir; PX4'ün boşluklu çalışma yolu sorunu için yalnızca geçici runtime `/tmp/iha_yumusak_inis.*` yolunda oluşturulur.

Başlatıcı açık PX4/Gazebo simülasyonlarını kapatır. Paket indirmez, PX4 kaynaklarını değiştirmez, preflight/failsafe korumalarını kapatmaz. Simülasyon dosyaları kurulu PX4 kaynaklarından kopyalanır. Gerçek araca bağlanmak için tasarlanmamıştır; bağlantı `127.0.0.1:14540` ile sınırlıdır.

**Ubuntu terminali:**

```bash
bash gorevi_baslat.sh
# Örnek: 10 m irtifa, 12 sn hover, farklı rastgelelik tohumu
bash gorevi_baslat.sh --irtifa 10 --hover 12 --tohum 7
```

Eksik bağımlılık varsa önce kendi Ubuntu ortamınızda `python3 -m pip install -r requirements.txt` ile hazırlayın; launcher otomatik kurulum yapmaz. PX4 dizini farklıysa `PX4_DIR=/tam/yol/PX4-Autopilot bash gorevi_baslat.sh` kullanın.

## Alçalma profili ve kontrol

| Zemine göre tahmini yükseklik | Düşey alçalma hız komutu |
|---|---:|
| 4 m ve üstü | 0,80 m/s |
| 4 → 1 m | Doğrusal olarak 0,80 → 0,30 m/s |
| 1 → 0,25 m | Doğrusal olarak 0,30 → 0,12 m/s |
| 0,25 m ve altı | 0,12 m/s |

Bu değerler **komuttur**, gerçekleşen hız ayrı telemetriden ölçülür. Düşey komut değişimi 0,35 m/s² ile sınırlandırılır. Temas doğrulamasında aşağı hız isteği 0,08 m/s olur; sıfır yükseklik tek başına motor kesmez.

Yatay eksende konum hatası için PI kontrolü ve ölçülen hıza bağlı sönümleme kullanılır. İntegral terimi rüzgârın kalıcı konum hatasını azaltır ve ±0,5 m/s ile sınırlandırılır. Yatay hız komutu 1,5 m/s'yi geçmez. Hedef kalkış noktasının üstüdür. Kontrol yaklaşık 20 Hz çalışır; koordinatlar ENU olarak işlenir, MAVLink'e NED olarak çevrilir.

Yükseklik, uçuş öncesi zemindeki EKF konum ortalamasına göredir. Düz zemin varsayılır; LiDAR/terrain-following kullanılmaz. PX4 `EXTENDED_SYS_STATE`, heartbeat, yerel konum ve tutum mesajları takip edilir. Telemetri zaman aşımı, mod kaybı, rüzgâr yayını kesilmesi, 8 m yatay sapma veya toplam 240 s sınırı hata üretir. Hata halinde normal `NAV_LAND` isteği gönderilir; kabulü garanti değildir, mevcut PX4 failsafe ayarları geçerlidir.

## Rüzgâr

Ornstein–Uhlenbeck süreci, 3 s korelasyon zamanı ve başlangıç tohumu 42 kullanılır. Ortalama ENU vektörü (3,5; 1,0; 0) m/s; bileşen standart sapmaları (1,0; 0,8; 0,15) m/s'dir. Yatay büyüklük 6 m/s, düşey bileşen ±0,35 m/s ile sınırlandırılır. Aynı tohum ve aynı zaman adımları aynı diziyi üretir; gerçek zamanlı süreç zamanlaması farklı çalıştırmalarda küçük fark oluşturabilir.

Rüzgâr yayını ayrı iş parçacığında çalışır; Offboard akışını bekletmez. `WindEffects` dünya sistemi ve kopyalanan model linklerinde `enable_wind=true` birlikte yapılandırılır. Rüzgâr motorlar ARM olduktan sonra uygulanır ve iniş bitene kadar sürer. Yayın abonesi görülmezse uçuş başlatılmaz. Topic'in çalışması fizik kuvvetinin deneysel doğrulaması değildir.

Kuvvet ölçek katsayısı 0,1'dir. Model uzayda uniform ve basitleştirilmiştir; gerçek dron aerodinamiği, yer etkisi, bina/küp çevresi girdapları, rotorlar arası etkileşim veya CFD içermez. Sonuçlar gerçek uçuş sertifikasyonu/doğrulaması sayılmaz.

## Sonuçların değerlendirilmesi

`flight_completed` yalnızca havalanma, yer durumu ve disarm doğrulanırsa doğru olur. Yumuşak iniş için ayrıca:

| Ölçüt | Bu senaryodaki kabul sınırı |
|---|---:|
| 0,05–0,40 m aralığında EKF'den ölçülen en büyük aşağı hız | ≤0,35 m/s |
| Aynı aralıkta roll veya pitch mutlak değeri | ≤15° |
| Son yatay konum hatası | ≤1,0 m |
| Yaklaşma verisi | En az 5 örnek, en az 0,2 s zaman aralığı |

Bunlar ders senaryosu için tanımlanmış ölçütlerdir; bir standarttan alınmış limitler değildir. Gerçek temas anındaki hız/şok ölçülmez. Yaklaşma hızı, temas şiddetinin doğrudan ölçümü olarak sunulmaz. Uçuş tamamlandığı halde veri yetersizse veya bir sınır aşılırsa `soft_landing_criteria_met=false` olur.

Her çalıştırma için `kayitlar/<tarih_saat>/`:

- `ucus.csv`: Aşama, konum, yükseklik, gerçek/komut hızları, tutum, motor ve yerde olma durumu, rüzgâr komutları.
- `ruzgar.csv`: Yayınlanan rüzgâr vektörleri.
- `ruzgar_topic.txt`: WindEffects abone kontrolü.
- `sonuc.json`: Uçuşun ve yumuşak iniş ölçütlerinin ayrı değerlendirmesi.

Başlatma günlükleri `kayitlar/px4_son.log`, `gazebo_son.log`, `gorev_son.log` dosyalarındadır. Runtime yolu `runtime_son.txt` içine yazılır. Çıkış kodu 0: ölçütler sağlandı; 1: hata; 2: uçuş tamamlandı fakat ölçütler sağlanmadı/veri yetersiz.

## Dosyalar ve test

| Dosya | Görevi |
|---|---|
| `yumusak_inis.py` | MAVLink haberleşmesi, görev durumları, telemetri kaydı |
| `kontrol.py` | İniş hız profili, komut yumuşatma, değerlendirme |
| `ortam.py` | Dünya/model kopyası, WindEffects ve stokastik rüzgâr |
| `gorevi_baslat.sh` | Gazebo + PX4 + Python görevini başlatma |
| `Baslat.cmd` | Windows'ta tek tık başlatma |
| `test_yumusak_inis.py` | Profil, hata yolları, durum makinesi ve SDF üretimi testleri |

```bash
python3 -m unittest -v test_yumusak_inis.py
```

Testler Python standart kütüphanesiyle çalışır. Durum makinesi testlerinde ideal bir taklit araç kullanılır; testlerin geçmesi Gazebo uçuşunun veya rüzgâr fiziğinin doğrulanması değildir. Canlı sonuç dosyaları GitHub'a varsayılan olarak eklenmez. `.gitignore` kayıtları, önbellekleri ve üretilen model/runtime dosyalarını dışarıda tutar; kaynak kodları ve bu açıklamayı yüklemeniz yeterlidir.

## Teknik kaynaklar

- PX4 Gazebo kurulumu ve ortam değişkenleri: https://docs.px4.io/main/en/sim_gazebo_gz/
- PX4 Offboard kontrolü: https://docs.px4.io/main/en/flight_modes/offboard.html
- Gazebo Harmonic WindEffects: https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1WindEffects.html
- MAVLink mesaj tanımları: https://mavlink.io/en/messages/common.html
