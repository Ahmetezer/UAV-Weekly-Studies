# Kartlar, bağlantılar ve veri rollerinin seçimi

## Arduino Uno / Mega ve nRF24L01

| nRF24 pini | Uno | Mega 2560 |
|---|---|---|
| VCC | 3.3 V | 3.3 V |
| GND | GND | GND |
| CE | D7 | D9 |
| CSN | D8 | D53 |
| SCK | D13 | D52 |
| MOSI | D11 | D51 |
| MISO | D12 | D50 |
| IRQ | Kullanılmıyor | Kullanılmıyor |

RadioConfig.h Mega'yı derleme makrosundan tanır. Varsayılan verici Uno, alıcı Mega'dır.
Başka kablolama varsa CE/CSN değerlerini ilgili sketch'in RadioConfig.h dosyasında
değiştirin. SPI pinleri donanım SPI hatlarıdır. nRF24 beslemesi 3.3 V olmalıdır.
Modüle yakın 10–100 µF kondansatör ve ortak toprak, ani yük kaynaklı kopmaları azaltır.
PA/LNA modüllerinde yeterli ayrı 3.3 V regülatör gerekir; 5 V doğrudan uygulanmaz.

## İki ESP8266

Harici nRF24 bağlanmaz. Her kart bilgisayara ayrı USB/seri portla bağlanır.

| Rol | Çalışma biçimi | IP | İş |
|---|---|---|---|
| client | Wi-Fi erişim noktası/AP | 192.168.4.1 | Deneme başlatma, UDP gönderme, kontrollü paket atlama |
| server | Wi-Fi istasyon/STA | 192.168.4.2 | Paket varışı, bağlı AP RSSI örnekleri, özellik çıkarma ve varsa ML tahmini |

client kelimesi uygulama rolüdür; Wi-Fi erişim noktasını bu kart kurar.
server, ölçüm alabilmek için bu erişim noktasına bağlanır. Ağ adı AE-UAV-LAB,
deney parolası UavLab-2026, kanal 6, kontrol TCP portu 4210 ve UDP portu 4211'dir.
Bu bilgiler LabWire.h içinde iki tarafta aynı tutulur.

Sniffer ayrı bir çalışma modudur. Bir karta sniffer.ino yüklendiğinde o kart artık
aynı anda client/server firmware'ini çalıştırmaz. OBSERVE_CHANNEL varsayılan 6'dır.
Bu modu yalnız gözlem yapılacak deney ağında kullanın.
