// Vanguard flood sensor node — Phase 1 (ESP32-S3-DevKitC-1 N16R8).
//
// Same sensor, alarm and log logic as uno_sensor_test, plus a signed BLE
// broadcast so nearby phones can raise the alarm with no network. Broadcast
// only for now: the node accepts no connections until Phase 3.
//
// Arduino IDE: Board "ESP32S3 Dev Module", Flash Mode "QIO 80MHz",
// Flash Size "16MB", PSRAM "OPI PSRAM". Library: NimBLE-Arduino 2.x.
// Upload and Serial Monitor (115200) through the USB port labelled UART/COM.
// Commands: h = help, d = dump log, a = ack (clear log),
// c = recalibrate (container must be empty), p = print current packet.

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <mbedtls/md.h>

// ---- Pins (GPIO 35-37 are taken by the octal PSRAM on N16R8) ----
const uint8_t PIN_TRIG = 4;
const uint8_t PIN_ECHO = 5;  // 5V HC-SR04: use a 1k/2k divider. HC-SR04P on 3V3: direct.
const uint8_t PIN_LED_GREEN = 6;
const uint8_t PIN_LED_YELLOW = 7;
const uint8_t PIN_LED_RED = 15;
const uint8_t PIN_BUZZER = 16;

// ---- Node identity and packet signing ----
const uint16_t NODE_ID = 1;
// Prototype key, shared with the mobile app. A real deployment needs one key per node.
const char HMAC_KEY[] = "vanguard-dev-key-change-me";
const uint16_t COMPANY_ID = 0xFFFF;  // Bluetooth SIG ID reserved for testing
const uint8_t PACKET_TYPE_SENSOR = 0x01;
const size_t PACKET_LEN = 12;

// ---- Thresholds: water depth in cm above the empty-container calibration ----
const float WARN_CM = 3.0;
const float CRITICAL_CM = 6.0;
const float HYSTERESIS_CM = 0.5;  // stops the status flickering at a threshold

const unsigned long SAMPLE_MS = 500;       // how often to measure
const unsigned long BROADCAST_MS = 1000;   // how often to refresh the packet
const unsigned long LOG_EVERY_MS = 30000;  // how often to store a reading
const uint8_t MAX_FAILED_READS = 5;        // ~2.5 s without an echo = sensor fault

// Advertising interval, in the 0.625 ms units BLE uses.
const uint16_t ADV_INTERVAL_NORMAL = 1600;    // 1000 ms
const uint16_t ADV_INTERVAL_CRITICAL = 320;   // 200 ms

enum Status : uint8_t { NORMAL = 0, WARNING = 1, CRITICAL = 2, SENSOR_FAULT = 3 };

// One logged reading. uptimeS is seconds since boot; the phone turns it into
// Malaysia time on sync: reading_time = sync_time - (uptime_now - uptimeS).
struct Reading {
  uint16_t seq;
  uint32_t uptimeS;
  uint16_t levelMm;
  uint8_t status;
};

const uint16_t LOG_CAPACITY = 500;  // ~4 hours at one reading per 30 s; lost on reboot
Reading logBuf[LOG_CAPACITY];
uint16_t logHead = 0;  // next slot to write
uint16_t logCount = 0;
uint16_t nextLogSeq = 1;

Preferences prefs;
NimBLEAdvertising *advertising = nullptr;
uint8_t currentPacket[PACKET_LEN];
uint16_t broadcastSeq = 0;

float emptyDistanceCm = 0;
float currentLevelCm = 0;
uint8_t failedReads = 0;
Status status = NORMAL;
bool hasSample = false;
unsigned long lastSampleMs = 0;
unsigned long lastBroadcastMs = 0;
unsigned long lastLogMs = 0;

// ---------------------------------------------------------------- sensor

float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);  // ~5 m max
  if (us == 0) return -1;
  return us / 58.0;  // speed of sound, there and back
}

// Median of 5 pings: ignores the odd stray echo off the container wall.
float readDistanceMedianCm() {
  float s[5];
  uint8_t n = 0;
  for (uint8_t i = 0; i < 5; i++) {
    float d = readDistanceCm();
    if (d > 0) s[n++] = d;
    delay(30);
  }
  if (n == 0) return -1;
  for (uint8_t i = 1; i < n; i++) {
    float key = s[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > key) {
      s[j + 1] = s[j];
      j--;
    }
    s[j + 1] = key;
  }
  return s[n / 2];
}

// Measures the empty container and saves it to flash.
void calibrate() {
  Serial.println(F("Calibrating: keep the container EMPTY..."));
  float sum = 0;
  uint8_t n = 0;
  for (uint8_t i = 0; i < 10; i++) {
    float d = readDistanceMedianCm();
    if (d > 0) {
      sum += d;
      n++;
    }
  }
  if (n == 0) {
    Serial.println(F("Calibration FAILED: no echo. Check TRIG/ECHO wiring and power."));
    return;
  }
  emptyDistanceCm = sum / n;
  prefs.putFloat("empty_cm", emptyDistanceCm);
  Serial.print(F("Empty distance saved = "));
  Serial.print(emptyDistanceCm, 1);
  Serial.println(F(" cm"));
}

// Reuses the saved calibration so a reboot during a flood can't treat the
// water as the new "empty" level. Moved the sensor? Send c to recalibrate.
void loadCalibration() {
  emptyDistanceCm = prefs.getFloat("empty_cm", 0);
  if (emptyDistanceCm > 0) {
    Serial.print(F("Using saved empty distance = "));
    Serial.print(emptyDistanceCm, 1);
    Serial.println(F(" cm (send c to recalibrate)"));
  } else {
    calibrate();
  }
}

// Returns the water depth in cm, or -1 if the sensor gave no reading.
float readLevelCm() {
  if (emptyDistanceCm <= 0) return -1;
  float d = readDistanceMedianCm();
  if (d < 0) return -1;
  float level = emptyDistanceCm - d;
  return level < 0 ? 0 : level;
}

// ---------------------------------------------------------------- logic

Status nextStatus(Status cur, float level) {
  if (level >= CRITICAL_CM) return CRITICAL;
  if (cur == CRITICAL && level > CRITICAL_CM - HYSTERESIS_CM) return CRITICAL;
  if (level >= WARN_CM) return WARNING;
  if (cur == WARNING && level > WARN_CM - HYSTERESIS_CM) return WARNING;
  return NORMAL;
}

const __FlashStringHelper *statusName(Status s) {
  switch (s) {
    case WARNING: return F("WARNING");
    case CRITICAL: return F("CRITICAL");
    case SENSOR_FAULT: return F("SENSOR_FAULT");
    default: return F("NORMAL");
  }
}

void updateOutputs() {
  // Sensor fault: yellow blinks, because a dead sensor must not look like "safe".
  bool faultBlink = status == SENSOR_FAULT && (millis() / 500) % 2 == 0;
  digitalWrite(PIN_LED_GREEN, status == NORMAL ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, status == WARNING || faultBlink ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, status == CRITICAL ? HIGH : LOW);
  // Critical: beep 250 ms on / 250 ms off.
  bool beep = status == CRITICAL && (millis() / 250) % 2 == 0;
  digitalWrite(PIN_BUZZER, beep ? HIGH : LOW);
}

uint16_t levelMm() {
  return status == SENSOR_FAULT ? 0 : (uint16_t)(currentLevelCm * 10 + 0.5);
}

void storeReading() {
  Reading &r = logBuf[logHead];
  r.seq = nextLogSeq++;
  r.uptimeS = millis() / 1000;
  r.levelMm = levelMm();
  r.status = status;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) logCount++;  // when full, the oldest is overwritten
}

// ---------------------------------------------------------------- BLE packet

// type(1) node_id(2) level_mm(2) status(1) seq(2) hmac(4), little-endian.
// The hmac is the first 4 bytes of HMAC-SHA256 over the first 8 bytes.
bool buildPacket(uint8_t *out, uint16_t nodeId, uint16_t mm, uint8_t st, uint16_t seq) {
  out[0] = PACKET_TYPE_SENSOR;
  out[1] = nodeId & 0xFF;
  out[2] = nodeId >> 8;
  out[3] = mm & 0xFF;
  out[4] = mm >> 8;
  out[5] = st;
  out[6] = seq & 0xFF;
  out[7] = seq >> 8;
  uint8_t digest[32];
  int rc = mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                           (const uint8_t *)HMAC_KEY, strlen(HMAC_KEY),
                           out, 8, digest);
  if (rc != 0) return false;
  memcpy(out + 8, digest, 4);
  return true;
}

void printHex(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
  }
  Serial.println();
}

// Known answer shared with the mobile app's tests, so both sides sign alike.
void selfTestPacket() {
  const uint8_t expected[PACKET_LEN] = {0x01, 0x01, 0x00, 0x41, 0x00, 0x02,
                                        0x2A, 0x00, 0xC8, 0x06, 0xBB, 0x0D};
  uint8_t actual[PACKET_LEN];
  bool ok = buildPacket(actual, 1, 65, CRITICAL, 42) && memcmp(actual, expected, PACKET_LEN) == 0;
  Serial.println(ok ? F("Packet self-test PASS") : F("Packet self-test FAIL"));
}

void updateBroadcast() {
  uint16_t nextSeq = broadcastSeq + 1;
  uint8_t packet[PACKET_LEN];
  if (!buildPacket(packet, NODE_ID, levelMm(), status, nextSeq)) {
    Serial.println(F("! could not sign packet"));
    return;
  }

  uint8_t manufacturerData[2 + PACKET_LEN];
  manufacturerData[0] = COMPANY_ID & 0xFF;
  manufacturerData[1] = COMPANY_ID >> 8;
  memcpy(manufacturerData + 2, packet, PACKET_LEN);

  NimBLEAdvertisementData data;
  data.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  data.setManufacturerData(manufacturerData, sizeof(manufacturerData));

  uint16_t interval = status == CRITICAL ? ADV_INTERVAL_CRITICAL : ADV_INTERVAL_NORMAL;
  advertising->stop();
  advertising->setMinInterval(interval);
  advertising->setMaxInterval(interval);
  if (!advertising->setAdvertisementData(data) || !advertising->start()) {
    Serial.println(F("! could not start BLE broadcast"));
    return;
  }
  broadcastSeq = nextSeq;
  memcpy(currentPacket, packet, PACKET_LEN);
}

void setupBle() {
  char name[16];
  snprintf(name, sizeof(name), "VANGUARD-%04u", NODE_ID);
  NimBLEDevice::init(name);

  advertising = NimBLEDevice::getAdvertising();
  // Scannable but not connectable: nothing to connect to until Phase 3.
  advertising->setConnectableMode(BLE_GAP_CONN_MODE_NON);
  advertising->setDiscoverableMode(BLE_GAP_DISC_MODE_GEN);

  NimBLEAdvertisementData scanResponse;
  scanResponse.setName(name);
  advertising->enableScanResponse(true);
  advertising->setScanResponseData(scanResponse);
}

// ---------------------------------------------------------------- serial

void printHelp() {
  Serial.println(F("Commands: h help | d dump log | a ack (clear log) | c recalibrate | p packet"));
}

// Same fields the phone will read over BLE in Phase 3.
void dumpLog() {
  Serial.print(F("# uptime_now_s="));
  Serial.print(millis() / 1000);
  Serial.print(F(" count="));
  Serial.println(logCount);
  Serial.println(F("seq,uptime_s,level_mm,status"));
  uint16_t start = (logHead + LOG_CAPACITY - logCount) % LOG_CAPACITY;
  for (uint16_t i = 0; i < logCount; i++) {
    const Reading &r = logBuf[(start + i) % LOG_CAPACITY];
    Serial.print(r.seq);
    Serial.print(',');
    Serial.print(r.uptimeS);
    Serial.print(',');
    Serial.print(r.levelMm);
    Serial.print(',');
    Serial.println(r.status);
  }
  Serial.println(F("# end"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'h': printHelp(); break;
      case 'd': dumpLog(); break;
      case 'a':
        logCount = 0;
        Serial.println(F("# log cleared"));
        break;
      case 'c': calibrate(); break;
      case 'p':
        Serial.print(F("# packet "));
        printHex(currentPacket, PACKET_LEN);
        break;
      default: break;  // ignore newlines and anything else
    }
  }
}

// ---------------------------------------------------------------- main

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  // Power-on self test: each output on for a moment.
  const uint8_t outs[] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_BUZZER};
  for (uint8_t pin : outs) {
    digitalWrite(pin, HIGH);
    delay(200);
    digitalWrite(pin, LOW);
  }

  Serial.println(F("Vanguard flood sensor — Phase 1 (ESP32-S3)"));
  printHelp();
  selfTestPacket();

  prefs.begin("vanguard", false);
  loadCalibration();
  setupBle();
  updateBroadcast();
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    hasSample = true;
    Status next = status;
    float level = readLevelCm();
    if (level < 0) {
      Serial.println(F("! sensor read failed"));
      if (failedReads < MAX_FAILED_READS) failedReads++;
      if (failedReads >= MAX_FAILED_READS) next = SENSOR_FAULT;
    } else {
      failedReads = 0;
      currentLevelCm = level;
      next = nextStatus(status, level);
      // "label:value" pairs so Tools > Serial Plotter can graph it.
      Serial.print(F("level_cm:"));
      Serial.print(level, 1);
      Serial.print(F(" status:"));
      Serial.println(next);
    }
    if (next != status) {
      Serial.print(F("# status "));
      Serial.print(statusName(status));
      Serial.print(F(" -> "));
      Serial.println(statusName(next));
      status = next;
      lastBroadcastMs = now;
      updateBroadcast();  // phones hear about a status change straight away
    }
  }

  if (now - lastBroadcastMs >= BROADCAST_MS) {
    lastBroadcastMs = now;
    updateBroadcast();
  }

  if (hasSample && now - lastLogMs >= LOG_EVERY_MS) {
    lastLogMs = now;
    storeReading();
  }

  updateOutputs();
}
