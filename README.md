# İnsansız Hava Araçları Teknolojisi

Ahmet Ezer

Bu depo, ders kapsamındaki kablosuz haberleşme, şifreleme, frekans atlama ve İHA tespiti çalışmalarını içerir.

| Hafta | Çalışma | Kullanılan donanım / araç |
|---|---|---|
| [2. hafta](week2) | nRF24 haberleşmesi; AES-128 ve AES-256 | Arduino Uno, Mega 2560, nRF24L01 |
| [3. hafta](week3) | Wi-Fi kanal gözlemi, RSSI ve paket kaybı kaydı | İki ESP8266, Python |
| [4. hafta](week4) | AES-256 ile frekans atlamalı çift yönlü haberleşme | Arduino Uno, Mega 2560, nRF24L01 |
| [5. hafta](week5) | TinyML ile paket düşürme sınıflandırması; YOLO ile İHA tespiti | ESP8266, Python, Ultralytics |

Her haftanın bağlantıları, parametreleri ve çalıştırma adımları kendi README dosyasında bulunur. Python yardımcı modülleri ilgili çalışmanın lib klasöründedir.

## Kurulum

Python 3.11 veya 3.12 ile sanal ortam oluşturup bağımlılıkları kurun:

    py -3.12 -m venv .venv
    .venv\Scripts\python.exe -m pip install -r requirements.txt

Komutlardaki python yerine sanal ortamdaki .venv\Scripts\python.exe kullanılabilir. Yalnız seri veri toplamak için pyserial yeterlidir.

Arduino IDE kütüphaneleri: RF24 ve Crypto. Kart paketleri: Arduino AVR Boards ve ESP8266 Community. ESP8266 kart seçimi NodeMCU 1.0 (ESP-12E Module), seri port hızı 115200 baud.

ESP8266 kart yöneticisi adresi: https://arduino.esp8266.com/stable/package_esp8266com_index.json

## Teknik dokümanlar

- [RF24](https://nrf24.github.io/RF24/)
- [Arduino Crypto](https://rweather.github.io/arduinolibs/)
- [ESP8266 Arduino Core](https://arduino-esp8266.readthedocs.io/)
- [Ultralytics YOLO](https://docs.ultralytics.com/)

## Gazebo Harmonic + PX4 SITL Simülasyonları

Aşağıdaki çalışmalar 7 Aralık 2026 tarihli olup kesin hafta numarası belirtilmediğinden ayrı bir klasör altında toplanmıştır:

| Klasör | Çalışma | Araçlar / Notlar |
|---|---|---|
| [gazebo_sim_1_dron](gazebo_simulations/gazebo_sim_1_dron) | Tek dronla GPS tabanlı A -> B otonom uçuş ve iniş | PX4 SITL, Gazebo Harmonic, pymavlink |
| [gazebo_sim_2_dron](gazebo_simulations/gazebo_sim_2_dron) | İki dronlu telemetri paylaşımlı GPS formasyon uçuşu | PX4 SITL, Gazebo Harmonic, APF |
| [gazebo_sim_3_dron](gazebo_simulations/gazebo_sim_3_dron) | Rüzgârlı havada 3 dronlu formasyon geçişi (üçgen, dikey, yatay) | PX4 SITL, Weibull + Ornstein-Uhlenbeck rüzgâr |
| [gazebo_sim_kup_engel](gazebo_simulations/gazebo_sim_kup_engel) | Rüzgâr altında tek dronla küp engelin üstünden geçiş | PX4 SITL, Gazebo WindEffects (README'de canlı doğrulama durumu belirtilmiştir) |
| [gazebo_sim_yumusak_inis](gazebo_simulations/gazebo_sim_yumusak_inis) | Rüzgârlı havada tek dronla yumuşak iniş | PX4 SITL, Gazebo WindEffects (README'de canlı doğrulama durumu belirtilmiştir) |

## RF Spektrum ve Şelale (Waterfall) İzleme Çalışması

| Klasör | Çalışma | Araçlar / Notlar |
|---|---|---|
| [rf_spectrum_waterfall_monitor](rf_spectrum_waterfall_monitor) | 2.4 GHz kanal bazlı spektrum, şelale (waterfall) ve kanal kirliliği monitörü (Kanal 1–13, özellikle 12/13) | ESP32, Ebyte E01-ML01DP5 (
RF24L01+ PA+LNA), WebSerial (web/index.html) |

## Yardımcı Belgeler

- [Donanım ve Bağlantı Şeması](docs/DONANIM.md)
- [Kaynaklar ve Katkı Kaydı](docs/KAYNAKLAR.md)
