/*
 * ESP32 2.4 GHz Spektrum, Kanal Kirliligi ve Kanal 12/13 Dinleyici (ALICI)
 * -------------------------------------------------------------------------
 * Donanim:
 *   - Klasik ESP32 (ESP32-D0WD-V3 vb.) -> COM5
 *   - Opsiyonel: Ebyte E01-ML01DP5 (nRF24L01+ PA+LNA) SPI baglantisi
 *     SCK=18, MISO=19, MOSI=23, CE=4, CSN=5, VCC=3.3V, GND=GND
 *
 * Ozellikler:
 *   - Turkiye / Avrupa (ETSI) ulke ayari ile Wi-Fi Kanal 1 - 13 tarama (12 ve 13 dahil!)
 *   - Secili kanalda Promiscuous (dinleme) modu: pkt/sn, yonetim/veri/kontrol, RSSI, doluluk
 *   - E01-ML01DP5 bagliysa 2400-2525 MHz arasi 1 MHz cozunurluklu gercek RF (RPD) taramasi
 *   - web/index.html arayuzune 115200 baud JSON satirlari aktarir
 *
 * Seri Komutlar:
 *   SCAN         -> Tek seferlik tam tarama yap (Wi-Fi 1-13 + nRF24 RPD)
 *   MODE SWEEP   -> Surekli tarama moduna don
 *   LISTEN <1-13>-> Belirtilen kanali canli dinle (ornek: LISTEN 12, LISTEN 13)
 *   STATUS       -> Cihaz durumunu yazdir
 */

#include <Arduino.h>
#include <WiFi.h>
#include <SPI.h>
#include "esp_wifi.h"

// Ebyte E01-ML01DP5 (nRF24L01+) pin ayarlari
#define USE_NRF24 1
#define NRF_CE_PIN 4
#define NRF_CSN_PIN 5

#if USE_NRF24
#include <RF24.h>
RF24 radio(NRF_CE_PIN, NRF_CSN_PIN);
#endif

static bool nrfAvailable = false;
static bool sweepMode = true;
static uint8_t listenChannel = 12;
static unsigned long lastSweepMs = 0;
static unsigned long lastListenReportMs = 0;

// Promiscuous dinleme istatistikleri (ISR / callback tarafindan guncellenir)
static volatile uint32_t rxTotalPkts = 0;
static volatile uint32_t rxMgmtPkts = 0;
static volatile uint32_t rxDataPkts = 0;
static volatile uint32_t rxCtrlPkts = 0;
static volatile int32_t rxRssiSum = 0;
static volatile int8_t rxRssiMax = -127;

// nRF24 126 kanal RPD hit dizisi (2400..2525 MHz)
static uint8_t nrfHits[126];

static void IRAM_ATTR wifiPromiscuousCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (!buf) return;
  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
  int8_t rssi = pkt->rx_ctrl.rssi;

  rxTotalPkts++;
  if (type == WIFI_PKT_MGMT) rxMgmtPkts++;
  else if (type == WIFI_PKT_DATA) rxDataPkts++;
  else if (type == WIFI_PKT_CTRL) rxCtrlPkts++;

  rxRssiSum += rssi;
  if (rssi > rxRssiMax) rxRssiMax = rssi;
}

static const char *encToStr(wifi_auth_mode_t auth) {
  switch (auth) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA";
    case WIFI_AUTH_WPA2_PSK: return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-ENT";
    case WIFI_AUTH_WPA3_PSK: return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
    default: return "OTHER";
  }
}

static String escapeJson(const String &in) {
  String out;
  out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if ((uint8_t)c < 32) {
      out += ' ';
    } else {
      out += c;
    }
  }
  return out;
}

static void resetListenCounters() {
  noInterrupts();
  rxTotalPkts = 0;
  rxMgmtPkts = 0;
  rxDataPkts = 0;
  rxCtrlPkts = 0;
  rxRssiSum = 0;
  rxRssiMax = -127;
  interrupts();
}

static void applyCountryTR() {
  wifi_country_t country = {
    .cc = "TR",
    .schan = 1,
    .nchan = 13,
    .policy = WIFI_COUNTRY_POLICY_MANUAL
  };
  esp_wifi_set_country(&country);
}

static void sendStatus() {
  Serial.print("{\"type\":\"status\",\"chip\":\"ESP32\",\"nrf24\":");
  Serial.print(nrfAvailable ? "true" : "false");
  Serial.print(",\"mode\":\"");
  Serial.print(sweepMode ? "sweep" : "listen");
  Serial.print("\",\"ch\":");
  Serial.print(listenChannel);
  Serial.println(",\"country\":\"TR\"}");
}

static void performNrfSweep(uint8_t passes) {
  memset(nrfHits, 0, sizeof(nrfHits));
#if USE_NRF24
  if (!nrfAvailable) return;
  radio.stopListening();
  for (uint8_t p = 0; p < passes; p++) {
    for (uint8_t ch = 0; ch < 126; ch++) {
      radio.setChannel(ch);
      radio.startListening();
      delayMicroseconds(180);
      if (radio.testRPD()) {
        if (nrfHits[ch] < 255) nrfHits[ch]++;
      }
      radio.stopListening();
    }
  }
#endif
}

static uint8_t sampleNrfWifiChannel(uint8_t wifiCh, uint8_t samples) {
#if USE_NRF24
  if (!nrfAvailable) return 0;
  // Wi-Fi kanal c merkez frekansi = 2407 + 5*c => nRF kanali = 7 + 5*c
  int center = 7 + 5 * (int)wifiCh;
  uint16_t hits = 0;
  uint16_t total = 0;
  radio.stopListening();
  for (uint8_t s = 0; s < samples; s++) {
    for (int offset = -8; offset <= 8; offset += 4) {
      int k = center + offset;
      if (k < 0 || k > 125) continue;
      radio.setChannel((uint8_t)k);
      radio.startListening();
      delayMicroseconds(170);
      if (radio.testRPD()) hits++;
      total++;
      radio.stopListening();
    }
  }
  return total ? (uint8_t)((hits * 100UL) / total) : 0;
#else
  (void)wifiCh;
  (void)samples;
  return 0;
#endif
}

static void runFullScan() {
  esp_wifi_set_promiscuous(false);
  applyCountryTR();

  // 1) nRF24 fiziksel spektrum taramasi (varsa)
  const uint8_t nrfPasses = 12;
  performNrfSweep(nrfPasses);

  // 2) Wi-Fi aktif/pasif tarama (Kanal 1 - 13)
  int n = WiFi.scanNetworks(false, true, false, 150);
  if (n < 0) n = 0;

  // JSON cikti olustur
  Serial.print("{\"type\":\"scan\",\"ts\":");
  Serial.print(millis());
  Serial.print(",\"nrf24\":");
  Serial.print(nrfAvailable ? "true" : "false");
  Serial.print(",\"nrf_passes\":");
  Serial.print(nrfAvailable ? nrfPasses : 0);

  // AP listesi
  Serial.print(",\"aps\":[");
  bool firstAp = true;
  for (int i = 0; i < n; i++) {
    int32_t ch = WiFi.channel(i);
    if (ch < 1 || ch > 14) continue;
    if (!firstAp) Serial.print(',');
    firstAp = false;
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) ssid = "<gizli>";
    Serial.print("{\"ssid\":\"");
    Serial.print(escapeJson(ssid));
    Serial.print("\",\"bssid\":\"");
    Serial.print(WiFi.BSSIDstr(i));
    Serial.print("\",\"ch\":");
    Serial.print(ch);
    Serial.print(",\"rssi\":");
    Serial.print(WiFi.RSSI(i));
    Serial.print(",\"enc\":\"");
    Serial.print(encToStr(WiFi.encryptionType(i)));
    Serial.print("\"}");
  }
  Serial.print(']');

  // nRF24 0..99 (2400..2499 MHz) hit dizisi
  Serial.print(",\"nrf\":[");
  if (nrfAvailable) {
    for (uint8_t ch = 0; ch < 100; ch++) {
      if (ch > 0) Serial.print(',');
      Serial.print(nrfHits[ch]);
    }
  }
  Serial.println("]}");

  WiFi.scanDelete();
}

static void enterListenMode(uint8_t ch) {
  if (ch < 1) ch = 1;
  if (ch > 13) ch = 13;
  listenChannel = ch;
  sweepMode = false;

  applyCountryTR();
  esp_wifi_set_promiscuous(false);
  esp_wifi_set_promiscuous_rx_cb(&wifiPromiscuousCb);
  esp_wifi_set_channel(listenChannel, WIFI_SECOND_CHAN_NONE);
  resetListenCounters();
  esp_wifi_set_promiscuous(true);
  lastListenReportMs = millis();

  sendStatus();
}

static void enterSweepMode() {
  esp_wifi_set_promiscuous(false);
  sweepMode = true;
  lastSweepMs = 0;
  sendStatus();
}

static void handleCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "STATUS") {
    sendStatus();
  } else if (cmd == "SCAN") {
    bool wasListen = !sweepMode;
    uint8_t prevCh = listenChannel;
    runFullScan();
    if (wasListen) {
      enterListenMode(prevCh);
    }
  } else if (cmd == "MODE SWEEP" || cmd == "SWEEP") {
    enterSweepMode();
  } else if (cmd.startsWith("LISTEN ")) {
    int ch = cmd.substring(7).toInt();
    if (ch >= 1 && ch <= 13) {
      enterListenMode((uint8_t)ch);
    } else {
      Serial.println("{\"type\":\"error\",\"msg\":\"Gecersiz kanal (1-13)\"}");
    }
  } else {
    Serial.print("{\"type\":\"error\",\"msg\":\"Bilinmeyen komut: ");
    Serial.print(escapeJson(cmd));
    Serial.println("\"}");
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, false);
  delay(100);
  applyCountryTR();

#if USE_NRF24
  SPI.begin(18, 19, 23, NRF_CSN_PIN);
  if (radio.begin()) {
    radio.setAutoAck(false);
    radio.setPALevel(RF24_PA_MIN);
    radio.setDataRate(RF24_2MBPS);
    radio.setAddressWidth(3);
    radio.disableCRC();
    radio.startListening();
    radio.stopListening();
    nrfAvailable = true;
  } else {
    nrfAvailable = false;
  }
#endif

  sendStatus();
  lastSweepMs = millis() - 3000;
}

void loop() {
  // Seri port komut okuma
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    handleCommand(line);
  }

  unsigned long now = millis();

  if (sweepMode) {
    if (now - lastSweepMs >= 3200) {
      lastSweepMs = now;
      runFullScan();
    }
  } else {
    // Promiscuous dinleme raporu (saniyede 1)
    if (now - lastListenReportMs >= 1000) {
      unsigned long dt = now - lastListenReportMs;
      lastListenReportMs = now;

      noInterrupts();
      uint32_t total = rxTotalPkts;
      uint32_t mgmt = rxMgmtPkts;
      uint32_t data = rxDataPkts;
      uint32_t ctrl = rxCtrlPkts;
      int32_t rssiSum = rxRssiSum;
      int8_t rssiMax = rxRssiMax;
      rxTotalPkts = 0;
      rxMgmtPkts = 0;
      rxDataPkts = 0;
      rxCtrlPkts = 0;
      rxRssiSum = 0;
      rxRssiMax = -127;
      interrupts();

      float scale = dt > 0 ? (1000.0f / (float)dt) : 1.0f;
      uint32_t pps = (uint32_t)(total * scale);
      int rssiAvg = total > 0 ? (int)(rssiSum / (int32_t)total) : -100;
      if (total == 0) rssiMax = -100;

      // E01-ML01DP5 varsa secili Wi-Fi kanalinda RF enerji ornekle
      uint8_t nrfHitPct = sampleNrfWifiChannel(listenChannel, 8);

      // Kanal mesguliyet / kirlilik tahmini (0-100)
      int pktScore = (int)(pps * 0.45f);
      if (pktScore > 75) pktScore = 75;
      int nrfScore = (int)(nrfHitPct * 0.65f);
      int busy = pktScore + nrfScore;
      if (busy > 100) busy = 100;

      Serial.print("{\"type\":\"listen\",\"ts\":");
      Serial.print(now);
      Serial.print(",\"ch\":");
      Serial.print(listenChannel);
      Serial.print(",\"freq\":");
      Serial.print(2407 + 5 * listenChannel);
      Serial.print(",\"pkts\":");
      Serial.print(pps);
      Serial.print(",\"mgmt\":");
      Serial.print(mgmt);
      Serial.print(",\"data\":");
      Serial.print(data);
      Serial.print(",\"ctrl\":");
      Serial.print(ctrl);
      Serial.print(",\"rssi_avg\":");
      Serial.print(rssiAvg);
      Serial.print(",\"rssi_max\":");
      Serial.print(rssiMax);
      Serial.print(",\"nrf_hit\":");
      Serial.print(nrfHitPct);
      Serial.print(",\"busy\":");
      Serial.print(busy);
      Serial.println('}');
    }
  }
}
