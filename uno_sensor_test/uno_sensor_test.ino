// Vanguard flood sensor node — Phase 0 test bench (Arduino Uno).
//
// Measures water level with an HC-SR04, drives green/yellow/red LEDs and a
// buzzer, and keeps a small ring buffer of readings (the same log the ESP32
// will later hand to phones over BLE). Everything except the pin numbers and
// the BLE part ports straight to the ESP32-S3.
//
// Serial Monitor: 115200 baud. Commands: h = help, d = dump log,
// a = ack (clear log), c = recalibrate (cup must be empty).

#include <Arduino.h>

// ---- Pins (change these when moving to the ESP32-S3: avoid GPIO 35-37) ----
const uint8_t PIN_TRIG = 9;
const uint8_t PIN_ECHO = 10;
const uint8_t PIN_LED_GREEN = 4;
const uint8_t PIN_LED_YELLOW = 5;
const uint8_t PIN_LED_RED = 6;
const uint8_t PIN_BUZZER = 7;

// Set to 1 to fake the water level with a potentiometer on A0 (no HC-SR04 needed).
#define USE_POT_SIMULATION 0
const uint8_t PIN_POT = A0;
const float POT_MAX_LEVEL_CM = 15.0;

// ---- Thresholds: water depth in cm above the empty-container calibration ----
const float WARN_CM = 3.0;
const float CRITICAL_CM = 6.0;
const float HYSTERESIS_CM = 0.5;  // stops the status flickering at a threshold

const unsigned long SAMPLE_MS = 500;      // how often to measure
const unsigned long LOG_EVERY_MS = 5000;  // how often to store a reading (30 s on the real node)

enum Status : uint8_t { NORMAL = 0, WARNING = 1, CRITICAL = 2 };

// One logged reading. uptimeS is seconds since boot; the phone turns it into
// Malaysia time on sync: reading_time = sync_time - (uptime_now - uptimeS).
struct Reading {
  uint16_t seq;
  uint32_t uptimeS;
  uint16_t levelMm;
  uint8_t status;
};

const uint8_t LOG_CAPACITY = 60;  // ~540 bytes; the Uno only has 2 KB of RAM
Reading logBuf[LOG_CAPACITY];
uint8_t logHead = 0;  // next slot to write
uint8_t logCount = 0;
uint16_t nextSeq = 1;

float emptyDistanceCm = 0;
float currentLevelCm = 0;
bool hasReading = false;
Status status = NORMAL;
unsigned long lastSampleMs = 0;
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

void calibrate() {
#if USE_POT_SIMULATION
  Serial.println(F("Pot simulation: no calibration needed."));
#else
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
    emptyDistanceCm = 0;
    Serial.println(F("Calibration FAILED: no echo. Check TRIG/ECHO wiring and 5V/GND."));
    return;
  }
  emptyDistanceCm = sum / n;
  Serial.print(F("Empty distance = "));
  Serial.print(emptyDistanceCm, 1);
  Serial.println(F(" cm"));
#endif
}

// Returns the water depth in cm, or -1 if the sensor gave no reading.
float readLevelCm() {
#if USE_POT_SIMULATION
  return analogRead(PIN_POT) * POT_MAX_LEVEL_CM / 1023.0;
#else
  if (emptyDistanceCm <= 0) return -1;
  float d = readDistanceMedianCm();
  if (d < 0) return -1;
  float level = emptyDistanceCm - d;
  return level < 0 ? 0 : level;
#endif
}

// ---------------------------------------------------------------- logic

Status nextStatus(Status cur, float level) {
  if (level >= CRITICAL_CM) return CRITICAL;
  if (cur == CRITICAL && level > CRITICAL_CM - HYSTERESIS_CM) return CRITICAL;
  if (level >= WARN_CM) return WARNING;
  if (cur != NORMAL && level > WARN_CM - HYSTERESIS_CM) return WARNING;
  return NORMAL;
}

const __FlashStringHelper *statusName(Status s) {
  switch (s) {
    case WARNING: return F("WARNING");
    case CRITICAL: return F("CRITICAL");
    default: return F("NORMAL");
  }
}

void updateOutputs() {
  digitalWrite(PIN_LED_GREEN, status == NORMAL ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, status == WARNING ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, status == CRITICAL ? HIGH : LOW);
  // Critical: beep 250 ms on / 250 ms off.
  bool beep = status == CRITICAL && (millis() / 250) % 2 == 0;
  digitalWrite(PIN_BUZZER, beep ? HIGH : LOW);
}

void storeReading() {
  Reading &r = logBuf[logHead];
  r.seq = nextSeq++;
  r.uptimeS = millis() / 1000;
  r.levelMm = (uint16_t)(currentLevelCm * 10 + 0.5);
  r.status = status;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) logCount++;  // when full, the oldest is overwritten
}

// ---------------------------------------------------------------- serial

void printHelp() {
  Serial.println(F("Commands: h help | d dump log | a ack (clear log) | c recalibrate"));
}

// Same fields the phone will read over BLE in Phase 3.
void dumpLog() {
  Serial.print(F("# uptime_now_s="));
  Serial.print(millis() / 1000);
  Serial.print(F(" count="));
  Serial.println(logCount);
  Serial.println(F("seq,uptime_s,level_mm,status"));
  uint8_t start = (logHead + LOG_CAPACITY - logCount) % LOG_CAPACITY;
  for (uint8_t i = 0; i < logCount; i++) {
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

  Serial.println(F("Vanguard flood sensor — Phase 0 (Uno)"));
  printHelp();
  calibrate();
}

void loop() {
  handleSerial();

  unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    float level = readLevelCm();
    if (level < 0) {
      Serial.println(F("! sensor read failed"));
    } else {
      currentLevelCm = level;
      hasReading = true;
      Status next = nextStatus(status, level);
      if (next != status) {
        Serial.print(F("# status "));
        Serial.print(statusName(status));
        Serial.print(F(" -> "));
        Serial.println(statusName(next));
        status = next;
      }
      // "label:value" pairs so Tools > Serial Plotter can graph it.
      Serial.print(F("level_cm:"));
      Serial.print(level, 1);
      Serial.print(F(" status:"));
      Serial.println(status);
    }
  }

  if (hasReading && now - lastLogMs >= LOG_EVERY_MS) {
    lastLogMs = now;
    storeReading();
  }

  updateOutputs();
}
