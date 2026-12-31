/*
 * ESP32 + Ebyte E01-ML01DP5 (nRF24L01+ PA+LNA) Test Vericisi (2. KART)
 * -------------------------------------------------------------------
 * Bu kodu arkadasinin bilgisayarina bagli 2. ESP32'ye yukleyin.
 * E01-ML01DP5 pin baglantisi:
 *   SCK=18, MISO=19, MOSI=23, CE=4, CSN=5, VCC=3.3V, GND=GND
 *
 * GUVENLIK / DONANIM NOTU:
 *   - Yayin yapmadan once E01-ML01DP5'in SMA ANTENINI MUTLAKA TAKIN!
 *   - Test icin dusuk guc (RF24_PA_LOW) ile baslar; aliciyi bogmaz ve 3.3V hattini yormaz.
 *
 * Seri Monitor Komutlari (115200 baud, Newline):
 *   12        -> Wi-Fi Kanal 12 (2467 MHz / nRF ch 67) paket testi
 *   13        -> Wi-Fi Kanal 13 (2472 MHz / nRF ch 72) paket testi
 *   1..13     -> Ilgili Wi-Fi merkez frekansinda paket testi
 *   C12       -> Wi-Fi Kanal 12 (2467 MHz) surekli tasiyici (Const Carrier)
 *   C13       -> Wi-Fi Kanal 13 (2472 MHz) surekli tasiyici (Const Carrier)
 *   SWEEP     -> Kanal 12 ve Kanal 13 arasinda 4 saniyede bir gecis yapar
 *   PWR MIN   -> En dusuk guc
 *   PWR LOW   -> Dusuk guc (onerilen)
 *   PWR HIGH  -> Yuksek guc (dikkat: 3.3V besleme guclu olmali)
 *   0 / STOP  -> Yayini durdur
 */

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>

#define NRF_CE_PIN 4
#define NRF_CSN_PIN 5

RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);

enum TxMode {
  MODE_IDLE,
  MODE_PACKET,
  MODE_CARRIER,
  MODE_SWEEP_12_13
};

static TxMode txMode = MODE_IDLE;
static rf24_pa_dbm_e currentPaLevel = RF24_PA_LOW;
static uint8_t currentWifiCh = 12;
static uint8_t currentNrfCh = 67;
static unsigned long lastSweepSwitch = 0;
static const uint8_t txAddr[5] = { 'E', 'S', 'P', 'R', 'F' };
static uint8_t payload[32];

static uint8_t wifiToNrfChannel(uint8_t wifiCh) {
  // Wi-Fi ch c = 2407 + 5*c MHz; nRF ch k = 2400 + k MHz => k = 7 + 5*c
  return (uint8_t)(7 + 5 * wifiCh);
}

static void stopTx() {
  if (txMode == MODE_CARRIER) {
    radio.stopConstCarrier();
  }
  radio.stopListening();
  txMode = MODE_IDLE;
  Serial.println("[DURDU] Yayin kapatildi.");
}

static void startPacketMode(uint8_t wifiCh) {
  if (txMode == MODE_CARRIER) {
    radio.stopConstCarrier();
  }
  currentWifiCh = wifiCh;
  currentNrfCh = wifiToNrfChannel(wifiCh);
  radio.stopListening();
  radio.setChannel(currentNrfCh);
  txMode = MODE_PACKET;
  Serial.printf("[PAKET TX] Wi-Fi Kanal %u | Merkez %u MHz | nRF Kanal %u\n",
                currentWifiCh, 2407 + 5 * currentWifiCh, currentNrfCh);
}

static void startCarrierMode(uint8_t wifiCh) {
  if (txMode == MODE_CARRIER) {
    radio.stopConstCarrier();
  }
  currentWifiCh = wifiCh;
  currentNrfCh = wifiToNrfChannel(wifiCh);
  radio.stopListening();
  radio.startConstCarrier(currentPaLevel, currentNrfCh);
  txMode = MODE_CARRIER;
  Serial.printf("[CARRIER TX] Wi-Fi Kanal %u | Merkez %u MHz | nRF Kanal %u\n",
                currentWifiCh, 2407 + 5 * currentWifiCh, currentNrfCh);
}

static void handleCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "0" || cmd == "STOP") {
    stopTx();
  } else if (cmd == "SWEEP") {
    if (txMode == MODE_CARRIER) radio.stopConstCarrier();
    txMode = MODE_SWEEP_12_13;
    currentWifiCh = 12;
    currentNrfCh = wifiToNrfChannel(12);
    radio.setChannel(currentNrfCh);
    lastSweepSwitch = millis();
    Serial.println("[SWEEP] Kanal 12 (2467 MHz) <-> Kanal 13 (2472 MHz) donusumlu yayin basladi.");
  } else if (cmd == "PWR MIN") {
    currentPaLevel = RF24_PA_MIN;
    radio.setPALevel(currentPaLevel);
    Serial.println("[GUC] RF24_PA_MIN ayarlandi.");
  } else if (cmd == "PWR LOW") {
    currentPaLevel = RF24_PA_LOW;
    radio.setPALevel(currentPaLevel);
    Serial.println("[GUC] RF24_PA_LOW ayarlandi.");
  } else if (cmd == "PWR HIGH") {
    currentPaLevel = RF24_PA_HIGH;
    radio.setPALevel(currentPaLevel);
    Serial.println("[GUC] RF24_PA_HIGH ayarlandi (anten takili oldugundan emin olun).");
  } else if (cmd.startsWith("C")) {
    int ch = cmd.substring(1).toInt();
    if (ch >= 1 && ch <= 13) {
      startCarrierMode((uint8_t)ch);
    } else {
      Serial.println("[HATA] Gecersiz kanal (ornek: C12 veya C13).");
    }
  } else {
    int ch = cmd.toInt();
    if (ch >= 1 && ch <= 13) {
      startPacketMode((uint8_t)ch);
    } else {
      Serial.println("[HATA] Komutlar: 1..13, C12, C13, SWEEP, PWR MIN/LOW/HIGH, 0");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  for (uint8_t i = 0; i < sizeof(payload); i++) {
    payload[i] = i;
  }

  SPI.begin(18, 19, 23, NRF_CSN_PIN);
  if (!radio.begin()) {
    Serial.println("[HATA] E01-ML01DP5 (nRF24L01+) bulunamadi! Pin/3.3V baglantisini kontrol edin.");
    while (true) {
      delay(1000);
    }
  }

  radio.setAutoAck(false);
  radio.disableCRC();
  radio.setDataRate(RF24_2MBPS);
  radio.setPALevel(RF24_PA_LOW);
  radio.openWritingPipe(txAddr);
  radio.stopListening();

  Serial.println("====================================================");
  Serial.println("Ebyte E01-ML01DP5 Test Vericisi HAZIR");
  Serial.println("Komutlar: 12 | 13 | C12 | C13 | SWEEP | 0 (Durdur)");
  Serial.println("UYARI: Yayindan once SMA anten takili olmali!");
  Serial.println("====================================================");
}

void loop() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  if (txMode == MODE_PACKET) {
    // Surekli kisa paket patlamasi -> RPD & spektrumda belirgin iz birakir
    radio.writeFast(payload, sizeof(payload));
    delayMicroseconds(200);
  } else if (txMode == MODE_SWEEP_12_13) {
    if (millis() - lastSweepSwitch >= 4000) {
      lastSweepSwitch = millis();
      currentWifiCh = (currentWifiCh == 12) ? 13 : 12;
      currentNrfCh = wifiToNrfChannel(currentWifiCh);
      radio.setChannel(currentNrfCh);
      Serial.printf("[SWEEP] Kanal %u (%u MHz / nRF %u)\n",
                    currentWifiCh, 2407 + 5 * currentWifiCh, currentNrfCh);
    }
    radio.writeFast(payload, sizeof(payload));
    delayMicroseconds(200);
  } else {
    delay(20);
  }
}
