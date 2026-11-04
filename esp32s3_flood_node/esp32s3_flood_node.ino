// Vanguard flood sensor node — Phase 1 (ESP32-S3-DevKitC-1 N16R8).
//
// Same sensor, alarm, log, LCD and barrier logic as uno_full_node, plus a signed
// BLE broadcast so nearby phones can raise the alarm with no network, and a signed
// Wi-Fi upload of its readings to the backend. A phone with no internet can also
// connect over BLE and hand it an SOS, which it passes on to the backend.
//
// Arduino IDE: Board "ESP32S3 Dev Module", Flash Mode "QIO 80MHz",
// Flash Size "16MB", PSRAM "OPI PSRAM". Libraries: NimBLE-Arduino 2.x, LiquidCrystal I2C.
// Upload and Serial Monitor (115200) through the USB port labelled UART/COM.
// Commands: h = help, d = dump log, a = ack (clear log),
// c = recalibrate (container must be empty), p = print current packet,
// w = Wi-Fi and upload status, s = SOS queue.
// Wi-Fi: copy secrets.example.h to secrets.h and fill it in. Left blank, the node
// runs without uploading.

#include <HTTPClient.h>
#include <LiquidCrystal_I2C.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <mbedtls/md.h>

#include "secrets.h"

// ---- Pins (GPIO 35-37 are taken by the octal PSRAM on N16R8) ----
const uint8_t PIN_TRIG = 4;
const uint8_t PIN_ECHO = 5;  // 5V HC-SR04: use a 1k/2k divider. HC-SR04P on 3V3: direct.
const uint8_t PIN_LED_GREEN = 6;
const uint8_t PIN_LED_YELLOW = 7;
const uint8_t PIN_LED_RED = 15;
const uint8_t PIN_BUZZER = 16;
const uint8_t PIN_SERVO = 18;
const uint8_t PIN_LCD_SDA = 8;  // LCD on 3V3, or through a level shifter if on 5V
const uint8_t PIN_LCD_SCL = 9;

// ---- Node identity and packet signing ----
const uint16_t NODE_ID = 1;
// Prototype key, shared with the mobile app. A real deployment needs one key per node.
const char HMAC_KEY[] = "vanguard-dev-key-change-me";
const uint16_t COMPANY_ID = 0xFFFF;  // Bluetooth SIG ID reserved for testing
const uint8_t PACKET_TYPE_SENSOR = 0x01;
const size_t PACKET_LEN = 12;

// ---- Thresholds: water depth in cm above the empty-container calibration ----
const float WARN_CM = 2.0;
const float CRITICAL_CM = 4.0;
const float HYSTERESIS_CM = 0.5;  // stops the status flickering at a threshold
const float SENSOR_MIN_CM = 2.0;  // the HC-SR04 can't measure closer than this

// ---- Barrier ----
const uint16_t GATE_OPEN_US = 544;     // servo pulse width at 0 degrees
const uint16_t GATE_CLOSED_US = 1472;  // servo pulse width at 90 degrees
const uint32_t SERVO_FREQ_HZ = 50;
const uint8_t SERVO_RES_BITS = 14;
const uint32_t SERVO_PERIOD_US = 20000;
const unsigned long GATE_MOVE_MS = 600;  // then the servo is released to stop it buzzing

const unsigned long SAMPLE_MS = 500;       // how often to measure
const unsigned long BROADCAST_MS = 1000;   // how often to refresh the packet
const unsigned long LOG_EVERY_MS = 30000;  // how often to store a reading
const uint8_t MAX_FAILED_READS = 5;        // ~2.5 s without an echo = sensor fault

// ---- Upload ----
const char UPLOAD_PATH[] = "/api/v1/iot/readings";
const char SOS_PATH[] = "/api/v1/iot/sos";
const uint8_t UPLOAD_BATCH = 20;            // readings per request
const unsigned long UPLOAD_RETRY_MS = 15000;
const unsigned long WIFI_RETRY_MS = 20000;
const uint32_t HTTP_TIMEOUT_MS = 15000;
const uint32_t UPLOAD_TASK_STACK = 12288;   // HTTPS needs a large stack

// ---- SOS relay ----
const char SOS_SERVICE_UUID[] = "7a1c0f10-6b1e-4d9a-9c35-2f6f3b8e4a01";
const char SOS_WRITE_UUID[] = "7a1c0f10-6b1e-4d9a-9c35-2f6f3b8e4a02";
const char SOS_STATUS_UUID[] = "7a1c0f10-6b1e-4d9a-9c35-2f6f3b8e4a03";
const uint8_t SOS_CAPACITY = 8;
const uint16_t SOS_WRITE_MAX = 512;    // one BLE attribute: hmac(4) + JSON
const uint8_t SOS_HMAC_LEN = 4;
const uint8_t SOS_ID_LEN = 36;         // a UUID
const uint8_t SOS_REF_MAX = 23;
const uint16_t BLE_MTU = 517;

// Advertising interval, in the 0.625 ms units BLE uses.
const uint16_t ADV_INTERVAL_NORMAL = 1600;    // 1000 ms
const uint16_t ADV_INTERVAL_CRITICAL = 320;   // 200 ms

enum Status : uint8_t { NORMAL = 0, WARNING = 1, CRITICAL = 2, SENSOR_FAULT = 3 };

// One logged reading. uptimeS is seconds since boot; the phone turns it into
// Malaysia time on sync: reading_time = sync_time - (uptime_now - uptimeS).
struct Reading {
  uint32_t seq;
  uint32_t uptimeS;
  uint16_t levelMm;
  uint8_t status;
};

const uint16_t LOG_CAPACITY = 500;  // ~4 hours at one reading per 30 s; lost on reboot
Reading logBuf[LOG_CAPACITY];
uint16_t logHead = 0;  // next slot to write
uint16_t logCount = 0;
uint32_t nextLogSeq = 1;
uint32_t lastUploadedSeq = 0;
uint32_t bootId = 0;  // tells the backend that seq restarted
SemaphoreHandle_t logLock;  // the upload task reads the log the alarm loop writes

// An SOS the node is holding. The JSON is kept as the phone signed it.
struct SosItem {
  bool used;
  bool delivered;
  char id[SOS_ID_LEN + 1];
  char reference[SOS_REF_MAX + 1];
  uint16_t len;
  char body[SOS_WRITE_MAX + 1];
};

SosItem sosQueue[SOS_CAPACITY];
SemaphoreHandle_t sosLock;  // BLE writes it, the upload task delivers it
NimBLECharacteristic *sosStatusChar = nullptr;

Preferences prefs;
NimBLEAdvertising *advertising = nullptr;
uint8_t currentPacket[PACKET_LEN];
uint16_t broadcastSeq = 0;

LiquidCrystal_I2C *lcd = nullptr;
char lcdLines[2][17];
bool gateClosed = false;
bool gateKnown = false;  // the position is unknown until the first reading
bool gateMoving = false;
unsigned long gateMoveStartMs = 0;

float emptyDistanceCm = 0;
float currentDistanceCm = 0;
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

// With a short empty distance the water can't get deep enough to read as critical.
void warnIfCriticalUnreachable() {
  if (emptyDistanceCm >= CRITICAL_CM + SENSOR_MIN_CM) return;
  Serial.println(F("! Empty distance too short: critical can never trigger. Aim the sensor at"));
  Serial.println(F("! something at least 15 cm away, then send c."));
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
  warnIfCriticalUnreachable();
}

// Reuses the saved calibration so a reboot during a flood can't treat the
// water as the new "empty" level. Moved the sensor? Send c to recalibrate.
void loadCalibration() {
  emptyDistanceCm = prefs.getFloat("empty_cm", 0);
  if (emptyDistanceCm > 0) {
    Serial.print(F("Using saved empty distance = "));
    Serial.print(emptyDistanceCm, 1);
    Serial.println(F(" cm (send c to recalibrate)"));
    warnIfCriticalUnreachable();
  } else {
    calibrate();
  }
}

// Returns the water depth in cm, or -1 if the sensor gave no reading.
float readLevelCm() {
  if (emptyDistanceCm <= 0) return -1;
  float d = readDistanceMedianCm();
  if (d < 0) return -1;
  currentDistanceCm = d;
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
  xSemaphoreTake(logLock, portMAX_DELAY);
  Reading &r = logBuf[logHead];
  r.seq = nextLogSeq++;
  r.uptimeS = millis() / 1000;
  r.levelMm = levelMm();
  r.status = status;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) logCount++;  // when full, the oldest is overwritten
  xSemaphoreGive(logLock);
}

// ---------------------------------------------------------------- barrier

void moveGate(bool closed) {
  gateClosed = closed;
  gateKnown = true;
  if (!gateMoving && !ledcAttach(PIN_SERVO, SERVO_FREQ_HZ, SERVO_RES_BITS)) {
    Serial.println(F("! could not start the servo signal"));
    return;
  }
  uint32_t pulseUs = closed ? GATE_CLOSED_US : GATE_OPEN_US;
  ledcWrite(PIN_SERVO, (pulseUs << SERVO_RES_BITS) / SERVO_PERIOD_US);
  gateMoving = true;
  gateMoveStartMs = millis();
  Serial.println(closed ? F("# barrier CLOSING") : F("# barrier OPENING"));
}

// Closes at critical and only reopens once the level is back to normal. With
// a sensor fault there is no level to act on, so the barrier stays where it is.
void updateGate() {
  if (status == CRITICAL && (!gateClosed || !gateKnown)) moveGate(true);
  else if (status == NORMAL && (gateClosed || !gateKnown)) moveGate(false);
  else if (status == WARNING && !gateKnown) moveGate(false);

  if (gateMoving && millis() - gateMoveStartMs >= GATE_MOVE_MS) {
    ledcDetach(PIN_SERVO);
    gateMoving = false;
  }
}

// ---------------------------------------------------------------- LCD

void setupLcd() {
  Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL);
  Wire.setTimeOut(50);  // a wiring fault must not freeze the alarm
  const uint8_t addresses[] = {0x27, 0x3F};
  for (uint8_t address : addresses) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      lcd = new LiquidCrystal_I2C(address, 16, 2);
      lcd->init();
      lcd->backlight();
      Serial.print(F("LCD found at 0x"));
      Serial.println(address, HEX);
      return;
    }
  }
  Serial.println(F("No LCD found: check SDA/SCL wiring. Carrying on without it."));
}

void writeLcdLine(uint8_t row, const char *text) {
  if (lcd == nullptr || strcmp(lcdLines[row], text) == 0) return;  // rewrite only on change
  strcpy(lcdLines[row], text);
  lcd->setCursor(0, row);
  lcd->print(text);
}

void updateLcd() {
  char level[8] = "--.-";
  if (status != SENSOR_FAULT) dtostrf(currentLevelCm, 4, 1, level);

  const char *statusText = "NORMAL";
  if (status == WARNING) statusText = "WARNING";
  else if (status == CRITICAL) statusText = "CRITICAL";
  else if (status == SENSOR_FAULT) statusText = "FAULT";

  char line[17];
  snprintf(line, sizeof(line), "Lvl %scm      ", level);
  writeLcdLine(0, line);
  snprintf(line, sizeof(line), "%-9s %-6s", statusText, !gateKnown ? "?" : gateClosed ? "CLOSED" : "OPEN");
  writeLcdLine(1, line);
}

// ---------------------------------------------------------------- BLE packet

// type(1) node_id(2) level_mm(2) status(1) seq(2) hmac(4), little-endian.
// The hmac is the first 4 bytes of HMAC-SHA256 over the first 8 bytes.
bool hmacSha256(const char *key, const uint8_t *data, size_t len, uint8_t *digest) {
  return mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                         (const uint8_t *)key, strlen(key), data, len, digest) == 0;
}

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
  if (!hmacSha256(HMAC_KEY, out, 8, digest)) return false;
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

// ---------------------------------------------------------------- SOS relay

void sosKey(uint8_t slot, char *key) {
  snprintf(key, 8, "sos%u", slot);
}

// Finds the phone's ID for this SOS in its JSON.
bool extractSosId(const char *body, char *id) {
  const char field[] = "\"client_request_id\":\"";
  const char *start = strstr(body, field);
  if (start == nullptr) return false;
  start += strlen(field);
  if (strlen(start) < SOS_ID_LEN || start[SOS_ID_LEN] != '"') return false;
  memcpy(id, start, SOS_ID_LEN);
  id[SOS_ID_LEN] = '\0';
  return true;
}

// Tells a connected phone how its SOS is doing: id|state|reference.
void notifySos(const char *id, const char *state, const char *reference) {
  if (sosStatusChar == nullptr) return;
  char status[SOS_ID_LEN + SOS_REF_MAX + 16];
  int len = snprintf(status, sizeof(status), "%s|%s|%s", id, state, reference);
  sosStatusChar->setValue((const uint8_t *)status, len);
  sosStatusChar->notify();
}

// Saved to flash first, so a restart can't lose an SOS the phone was told we have.
void receiveSos(const uint8_t *data, size_t len) {
  if (len <= SOS_HMAC_LEN || len > SOS_WRITE_MAX) {
    Serial.println(F("! SOS rejected: bad length"));
    return;
  }
  const uint8_t *json = data + SOS_HMAC_LEN;
  size_t jsonLen = len - SOS_HMAC_LEN;
  uint8_t digest[32];
  if (!hmacSha256(HMAC_KEY, json, jsonLen, digest) || memcmp(digest, data, SOS_HMAC_LEN) != 0) {
    Serial.println(F("! SOS rejected: bad signature"));
    return;
  }
  static char body[SOS_WRITE_MAX + 1];  // too big for the BLE task's stack; only it calls this
  memcpy(body, json, jsonLen);
  body[jsonLen] = '\0';
  char id[SOS_ID_LEN + 1];
  if (!extractSosId(body, id)) {
    Serial.println(F("! SOS rejected: no request ID"));
    return;
  }

  xSemaphoreTake(sosLock, portMAX_DELAY);
  int slot = -1;
  for (uint8_t i = 0; i < SOS_CAPACITY; i++) {
    if (sosQueue[i].used && strcmp(sosQueue[i].id, id) == 0) {
      // A retry: the phone only needs to hear where this one has got to.
      bool delivered = sosQueue[i].delivered;
      char reference[SOS_REF_MAX + 1];
      strcpy(reference, sosQueue[i].reference);
      xSemaphoreGive(sosLock);
      notifySos(id, delivered ? "delivered" : "waiting", reference);
      return;
    }
    if (slot < 0 && !sosQueue[i].used) slot = i;
  }
  // A delivered SOS is only kept to answer retries, so it can make room.
  for (uint8_t i = 0; slot < 0 && i < SOS_CAPACITY; i++) {
    if (sosQueue[i].delivered) slot = i;
  }
  if (slot < 0) {
    xSemaphoreGive(sosLock);
    Serial.println(F("! SOS rejected: queue full"));
    notifySos(id, "full", "");
    return;
  }

  char key[8];
  sosKey(slot, key);
  bool saved = prefs.putBytes(key, body, jsonLen) == jsonLen;
  SosItem &item = sosQueue[slot];
  item.used = true;
  item.delivered = false;
  strcpy(item.id, id);
  item.reference[0] = '\0';
  item.len = jsonLen;
  memcpy(item.body, body, jsonLen + 1);
  xSemaphoreGive(sosLock);

  Serial.print(F("# SOS received "));
  Serial.println(id);
  if (!saved) Serial.println(F("! SOS not saved to flash: lost if the node restarts"));
  notifySos(id, "waiting", "");
}

// Anything not yet delivered when the node last stopped.
void loadSosQueue() {
  uint8_t pending = 0;
  for (uint8_t i = 0; i < SOS_CAPACITY; i++) {
    char key[8];
    sosKey(i, key);
    if (!prefs.isKey(key)) continue;
    SosItem &item = sosQueue[i];
    size_t len = prefs.getBytes(key, item.body, SOS_WRITE_MAX);
    item.body[len] = '\0';
    if (len == 0 || !extractSosId(item.body, item.id)) {
      prefs.remove(key);
      continue;
    }
    item.used = true;
    item.len = len;
    pending++;
  }
  if (pending > 0) {
    Serial.print(F("# SOS waiting from before the restart: "));
    Serial.println(pending);
  }
}

class SosWriteCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *characteristic, NimBLEConnInfo &) override {
    NimBLEAttValue value = characteristic->getValue();
    receiveSos(value.data(), value.length());
  }
};

void printSosStatus() {
  xSemaphoreTake(sosLock, portMAX_DELAY);
  Serial.println(F("# SOS queue:"));
  for (uint8_t i = 0; i < SOS_CAPACITY; i++) {
    if (!sosQueue[i].used) continue;
    Serial.print(sosQueue[i].id);
    Serial.print(sosQueue[i].delivered ? F(" delivered ") : F(" waiting "));
    Serial.println(sosQueue[i].reference);
  }
  xSemaphoreGive(sosLock);
}

void setupBle() {
  char name[16];
  snprintf(name, sizeof(name), "VANGUARD-%04u", NODE_ID);
  NimBLEDevice::init(name);
  NimBLEDevice::setMTU(BLE_MTU);  // status updates must fit in one notification

  NimBLEServer *server = NimBLEDevice::createServer();
  NimBLEService *sosService = server->createService(SOS_SERVICE_UUID);
  NimBLECharacteristic *sosWrite = sosService->createCharacteristic(
      SOS_WRITE_UUID, NIMBLE_PROPERTY::WRITE, SOS_WRITE_MAX);
  static SosWriteCallbacks sosWriteCallbacks;
  sosWrite->setCallbacks(&sosWriteCallbacks);
  sosStatusChar = sosService->createCharacteristic(
      SOS_STATUS_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  sosService->start();
  server->start();

  advertising = NimBLEDevice::getAdvertising();
  advertising->setConnectableMode(BLE_GAP_CONN_MODE_UND);
  advertising->setDiscoverableMode(BLE_GAP_DISC_MODE_GEN);

  NimBLEAdvertisementData scanResponse;
  scanResponse.setName(name);
  advertising->enableScanResponse(true);
  advertising->setScanResponseData(scanResponse);
}

// ---------------------------------------------------------------- upload

bool wifiConfigured() {
  return strlen(WIFI_SSID) > 0 && strlen(BACKEND_URL) > 0;
}

uint16_t countUnsent() {
  xSemaphoreTake(logLock, portMAX_DELAY);
  uint16_t unsent = 0;
  uint16_t start = (logHead + LOG_CAPACITY - logCount) % LOG_CAPACITY;
  for (uint16_t i = 0; i < logCount; i++) {
    if (logBuf[(start + i) % LOG_CAPACITY].seq > lastUploadedSeq) unsent++;
  }
  xSemaphoreGive(logLock);
  return unsent;
}

// Copies the oldest readings not yet uploaded.
uint8_t takeUnsent(Reading *batch) {
  xSemaphoreTake(logLock, portMAX_DELAY);
  uint8_t n = 0;
  uint16_t start = (logHead + LOG_CAPACITY - logCount) % LOG_CAPACITY;
  for (uint16_t i = 0; i < logCount && n < UPLOAD_BATCH; i++) {
    const Reading &r = logBuf[(start + i) % LOG_CAPACITY];
    if (r.seq > lastUploadedSeq) batch[n++] = r;
  }
  xSemaphoreGive(logLock);
  return n;
}

String buildUploadBody(const Reading *batch, uint8_t n) {
  String body;
  body.reserve(80 + n * 60);
  body += "{\"node_id\":" + String(NODE_ID);
  body += ",\"boot_id\":" + String(bootId);
  body += ",\"uptime_s\":" + String(millis() / 1000);
  body += ",\"readings\":[";
  for (uint8_t i = 0; i < n; i++) {
    if (i > 0) body += ',';
    body += "{\"seq\":" + String(batch[i].seq);
    body += ",\"uptime_s\":" + String(batch[i].uptimeS);
    body += ",\"level_mm\":" + String(batch[i].levelMm);
    body += ",\"status\":" + String(batch[i].status) + "}";
  }
  body += "]}";
  return body;
}

// Signs the body and POSTs it. Returns the HTTP code, or a negative number if the
// request never completed.
int postSigned(const char *path, const String &body, String *response) {
  uint8_t digest[32];
  if (!hmacSha256(UPLOAD_KEY, (const uint8_t *)body.c_str(), body.length(), digest)) return -1;
  char signature[65];
  for (uint8_t i = 0; i < 32; i++) sprintf(signature + i * 2, "%02x", digest[i]);

  // The body is signed, so a prototype can skip checking the server's certificate.
  WiFiClientSecure secureClient;
  secureClient.setInsecure();
  WiFiClient plainClient;
  String url = String(BACKEND_URL) + path;
  bool https = url.startsWith("https");

  HTTPClient http;
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);
  bool started = https ? http.begin(secureClient, url) : http.begin(plainClient, url);
  if (!started) {
    Serial.println(F("! upload: bad BACKEND_URL"));
    return -1;
  }
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Node-Signature", signature);
  int code = http.POST(body);
  if (response != nullptr && code == 200) *response = http.getString();
  http.end();
  return code;
}

// True once the backend has confirmed it has the batch.
bool uploadBatch(const Reading *batch, uint8_t n) {
  int code = postSigned(UPLOAD_PATH, buildUploadBody(batch, n), nullptr);
  if (code != 200) {
    Serial.print(F("! upload failed, code "));
    Serial.println(code);
    return false;
  }
  return true;
}

// Finished with this slot's flash copy. Only call while holding sosLock.
void forgetSavedSos(uint8_t slot) {
  char key[8];
  sosKey(slot, key);
  prefs.remove(key);
}

// Delivers one waiting SOS. False if one is waiting but couldn't be delivered.
bool deliverNextSos() {
  static SosItem item;  // too big for the task's stack
  int slot = -1;
  xSemaphoreTake(sosLock, portMAX_DELAY);
  for (uint8_t i = 0; i < SOS_CAPACITY && slot < 0; i++) {
    if (sosQueue[i].used && !sosQueue[i].delivered) slot = i;
  }
  if (slot >= 0) item = sosQueue[slot];
  xSemaphoreGive(sosLock);
  if (slot < 0) return true;

  String body;
  body.reserve(item.len + 32);
  body += "{\"node_id\":" + String(NODE_ID) + ",\"request\":";
  body += item.body;
  body += "}";
  String response;
  int code = postSigned(SOS_PATH, body, &response);

  if (code == 200) {
    const char field[] = "\"reference\":\"";
    char reference[SOS_REF_MAX + 1] = "";
    int start = response.indexOf(field);
    if (start >= 0) {
      start += strlen(field);
      int end = response.indexOf('"', start);
      if (end > start && end - start <= SOS_REF_MAX) {
        response.substring(start, end).toCharArray(reference, sizeof(reference));
      }
    }
    xSemaphoreTake(sosLock, portMAX_DELAY);
    sosQueue[slot].delivered = true;
    strcpy(sosQueue[slot].reference, reference);
    forgetSavedSos(slot);
    xSemaphoreGive(sosLock);
    Serial.print(F("# SOS delivered "));
    Serial.println(reference);
    notifySos(item.id, "delivered", reference);
    return true;
  }
  if (code == 422) {
    // The backend will never accept this one, so it can't block the others.
    xSemaphoreTake(sosLock, portMAX_DELAY);
    sosQueue[slot].used = false;
    forgetSavedSos(slot);
    xSemaphoreGive(sosLock);
    Serial.println(F("! SOS rejected by the backend"));
    notifySos(item.id, "rejected", "");
    return true;
  }
  Serial.print(F("! SOS delivery failed, code "));
  Serial.println(code);
  return false;
}

// Runs apart from the alarm loop, so a slow network never delays the siren.
void uploadTask(void *) {
  bool wasConnected = false;
  unsigned long lastWifiTryMs = millis();
  Reading batch[UPLOAD_BATCH];

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));

    bool connected = WiFi.status() == WL_CONNECTED;
    if (connected != wasConnected) {
      wasConnected = connected;
      Serial.print(connected ? F("# Wi-Fi connected, IP ") : F("# Wi-Fi lost"));
      if (connected) Serial.print(WiFi.localIP());
      Serial.println();
    }
    if (!connected) {
      if (millis() - lastWifiTryMs >= WIFI_RETRY_MS) {
        lastWifiTryMs = millis();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      }
      continue;
    }

    // Someone asking for help goes ahead of the readings.
    if (!deliverNextSos()) {
      vTaskDelay(pdMS_TO_TICKS(UPLOAD_RETRY_MS));
      continue;
    }

    uint8_t n = takeUnsent(batch);
    if (n == 0) continue;
    if (uploadBatch(batch, n)) {
      xSemaphoreTake(logLock, portMAX_DELAY);
      lastUploadedSeq = batch[n - 1].seq;
      xSemaphoreGive(logLock);
      Serial.print(F("# uploaded "));
      Serial.print(n);
      Serial.print(F(" up to seq "));
      Serial.println(batch[n - 1].seq);
    } else {
      vTaskDelay(pdMS_TO_TICKS(UPLOAD_RETRY_MS));
    }
  }
}

void setupWifi() {
  if (!wifiConfigured()) {
    Serial.println(F("Wi-Fi not set in secrets.h: running without uploads."));
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  xTaskCreatePinnedToCore(uploadTask, "upload", UPLOAD_TASK_STACK, nullptr, 1, nullptr, 0);
}

void printWifiStatus() {
  if (!wifiConfigured()) {
    Serial.println(F("# Wi-Fi not set in secrets.h"));
    return;
  }
  Serial.print(F("# Wi-Fi "));
  Serial.print(WiFi.status() == WL_CONNECTED ? F("connected, IP ") : F("not connected"));
  if (WiFi.status() == WL_CONNECTED) Serial.print(WiFi.localIP());
  Serial.print(F(" | waiting to upload: "));
  Serial.println(countUnsent());
}

// ---------------------------------------------------------------- serial

void printHelp() {
  Serial.println(F("Commands: h help | d dump log | a ack (clear log) | c recalibrate | p packet | w Wi-Fi | s SOS"));
}

// Same fields the phone will read over BLE in Phase 3.
void dumpLog() {
  xSemaphoreTake(logLock, portMAX_DELAY);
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
  xSemaphoreGive(logLock);
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'h': printHelp(); break;
      case 'd': dumpLog(); break;
      case 'a':
        xSemaphoreTake(logLock, portMAX_DELAY);
        logCount = 0;
        xSemaphoreGive(logLock);
        Serial.println(F("# log cleared"));
        break;
      case 'c': calibrate(); break;
      case 'p':
        Serial.print(F("# packet "));
        printHex(currentPacket, PACKET_LEN);
        break;
      case 'w': printWifiStatus(); break;
      case 's': printSosStatus(); break;
      default: break;  // ignore newlines and anything else
    }
  }
}

// ---------------------------------------------------------------- main

void setup() {
  Serial.begin(115200);
  logLock = xSemaphoreCreateMutex();
  sosLock = xSemaphoreCreateMutex();
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  // Power-on self test: each output on for a moment. The servo stays still,
  // because a restart during a flood must not open a closed barrier.
  const uint8_t outs[] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_BUZZER};
  for (uint8_t pin : outs) {
    digitalWrite(pin, HIGH);
    delay(200);
    digitalWrite(pin, LOW);
  }

  Serial.println(F("Vanguard flood sensor — Phase 1 (ESP32-S3)"));
  printHelp();
  selfTestPacket();
  setupLcd();
  writeLcdLine(0, "Vanguard node   ");
  writeLcdLine(1, "Starting...     ");

  prefs.begin("vanguard", false);
  loadCalibration();
  loadSosQueue();
  setupBle();
  updateBroadcast();
  bootId = esp_random();
  setupWifi();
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
      Serial.print(F("empty_cm:"));
      Serial.print(emptyDistanceCm, 1);
      Serial.print(F(" dist_cm:"));
      Serial.print(currentDistanceCm, 1);
      Serial.print(F(" level_cm:"));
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
      lastLogMs = now;
      storeReading();     // and so does the backend
    }
    updateGate();
    updateLcd();
  }

  if (now - lastBroadcastMs >= BROADCAST_MS) {
    lastBroadcastMs = now;
    updateBroadcast();
  }

  if (hasSample && now - lastLogMs >= LOG_EVERY_MS) {
    lastLogMs = now;
    storeReading();
  }

  if (gateMoving) updateGate();
  updateOutputs();
}
