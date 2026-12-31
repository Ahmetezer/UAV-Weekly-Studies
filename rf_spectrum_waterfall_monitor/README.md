# ESP32 + Ebyte E01-ML01DP5: 2.4 GHz Spektrum & Kanal Kirliliği Monitörü

Bu proje, iki adet **ESP32 (`ESP32-D0WD-V3`) + Ebyte E01-ML01DP5 (`nRF24L01+ PA+LNA`)** kartıyla:
1. 2.4 GHz bandındaki tüm Wi-Fi kanallarının (**Kanal 1–13**, özellikle **Kanal 12 / 2467 MHz** ve **Kanal 13 / 2472 MHz**) özelliklerini ve **kanal kirliliğini (%)** hesaplar.
2. **En boş / temiz kanalı** otomatik önerir.
3. Tek tıkla **Kanal 12** veya **Kanal 13** dinleme (promiscuous + nRF24 RPD) moduna geçer.
4. Arkadaşının bilgisayarındaki 2. ESP32 + ML01DP5 ile Kanal 12/13 üzerinde test sinyali üretip canlı olarak spektrumda görmeni sağlar.
5. İnternet gerektirmeyen **Hazır Veri / Demo Modu** ve **CSV Rapor İndir** özelliğine sahiptir.

---

## Dosyalar

* [web/index.html](web/index.html) — Chrome/Edge ile doğrudan açılan WebSerial spektrum, şelale (waterfall) ve kanal kirliliği arayüzü.
* [esp32_scanner_rx/esp32_scanner_rx.ino](esp32_scanner_rx/esp32_scanner_rx.ino) — **Senin bilgisayarındaki (`COM5`) 1. ESP32** için alıcı / tarayıcı kodu.
* [esp32_ml01dp5_tx/esp32_ml01dp5_tx.ino](esp32_ml01dp5_tx/esp32_ml01dp5_tx.ino) — **Arkadaşının bilgisayarındaki 2. ESP32** için E01-ML01DP5 test vericisi kodu.

---

## 1. Hemen Denemek İçin (Arduino Beklemeden)

`web/index.html` dosyasını **Google Chrome** veya **Microsoft Edge** ile aç ve **`Hazır Veri / Demo Modu`** butonuna bas. Kanal tablosu, spektrum, şelale grafiği, Kanal 12/13 dinleme ve CSV indirme hemen çalışır.

---

## 2. Arduino IDE Kurulumu (Önemli Not)

Bilgisayarında şu an `arduino:esp32` (Arduino Nano ESP32) paketi kurulu; elindeki kart ise klasik **`ESP32-D0WD-V3`**. Kodu yüklemek için:

1. Arduino IDE → **Dosya → Tercihler → Ek Kart Yöneticisi URL'leri** bölümüne şunu ekle:
   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
2. **Araçlar → Kart → Kart Yöneticisi** → `esp32` ara → **Espressif Systems** tarafından yayınlanan **`esp32`** paketini kur.
3. Kart olarak **ESP32 Dev Module** ve port olarak **`COM5`** seç.
4. `RF24` kütüphanesi bilgisayarında zaten kurulu (`v1.6.2`).

---

## 3. Ebyte E01-ML01DP5 Pin Bağlantısı (Varsayılan)

| E01-ML01DP5 | ESP32 Pin |
| :--- | :--- |
| VCC | **3.3V** *(5V bağlamayın!)* |
| GND | GND |
| CE | GPIO **4** |
| CSN | GPIO **5** |
| SCK | GPIO **18** |
| MOSI | GPIO **23** |
| MISO | GPIO **19** |

> Kendi bağlantındaki `CE` ve `CSN` pinleri farklıysa `.ino` dosyalarının başındaki `NRF_CE_PIN` ve `NRF_CSN_PIN` değerlerini güncelle.
> **Uyarı:** `esp32_ml01dp5_tx.ino` ile yayın yapmadan önce **E01-ML01DP5'in SMA anteni mutlaka takılı olmalıdır.**

---

## 4. İki Bilgisayarla Canlı Demo Senaryosu

1. **Sen (1. ESP32 — `COM5`):** `esp32_scanner_rx.ino` yükle → Chrome/Edge'de `web/index.html` aç → **WebSerial Bağlan (`COM5`)**.
2. **Arkadaşın (2. ESP32):** `esp32_ml01dp5_tx.ino` yükle → Arduino Seri Monitör'ü (`115200` baud, *Newline*) aç.
3. Arkadaşın Seri Monitör'e sırayla şunları yazsın:
   * `12` → Wi-Fi **Kanal 12 (`2467 MHz`, nRF ch `67`)** paket yayını açılır. *(Veya `C12` ile sürekli taşıyıcı.)*
   * `13` → Wi-Fi **Kanal 13 (`2472 MHz`, nRF ch `72`)** paket yayını açılır. *(Veya `C13` ile sürekli taşıyıcı.)*
   * `SWEEP` → 4 saniyede bir Kanal 12 ↔ 13 geçişi yapar.
   * `0` → Yayını durdurur.
4. Sen arayüzden **Kanal 12 Dinle** / **Kanal 13 Dinle** butonlarına basıp kirlilik yüzdesinin (`%`) ve spektrumdaki turuncu `nRF24 RPD` tepesinin anlık değişimini hocaya göster.

---

## 5. Ham IQ Verisi İçin `esp-sdr`

Doğrudan ESP32'nin kendi Wi-Fi modeminden ham IQ verisi izlemek istersen arayüzün sağ üstündeki **`Ham IQ: ESP-SDR Aç`** butonuyla **[espargos.net/espsdr/app/](https://espargos.net/espsdr/app/)** sayfasını kullanabilirsin. *(Aynı anda iki web sekmesi aynı `COM5` portunu açamaz; birinden diğerine geçerken bağlantıyı kesmeyi unutma.)*
