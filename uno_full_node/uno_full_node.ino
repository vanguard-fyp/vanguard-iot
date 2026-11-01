// Vanguard flood sensor node — Maker UNO test of the local response parts.
//
// Adds to uno_sensor_test: a 16x2 I2C LCD anyone nearby can read, and a servo
// flood barrier that closes by itself. Libraries: LiquidCrystal I2C, Servo.
//
// Serial Monitor: 115200 baud. Commands: h = help, d = dump log,
// a = ack (clear log), c = recalibrate (container must be empty).

#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <Wire.h>

// ---- Pins ----
const uint8_t PIN_SERVO = 3;
const uint8_t PIN_LED_GREEN = 4;
const uint8_t PIN_LED_YELLOW = 5;
const uint8_t PIN_LED_RED = 6;
const uint8_t PIN_BUZZER = 7;
const uint8_t PIN_TRIG = 9;
const uint8_t PIN_ECHO = 10;
// LCD: SDA and SCL pins. Its address is found automatically.

// ---- Thresholds: water depth in cm above the empty-container calibration ----
const float WARN_CM = 3;
const float CRITICAL_CM = 6.0;
const float HYSTERESIS_CM = 0.5;  // stops the status flickering at a threshold

// ---- Barrier ----
const uint8_t GATE_OPEN_DEG = 0;
const uint8_t GATE_CLOSED_DEG = 90;
const unsigned long GATE_MOVE_MS = 600;  // then the servo is released to stop it buzzing

const unsigned long SAMPLE_MS = 500;      // how often to measure
const unsigned long LOG_EVERY_MS = 5000;  // how often to store a reading (30 s on the real node)
const uint8_t MAX_FAILED_READS = 5;       // ~2.5 s without an echo = sensor fault
const int EEPROM_EMPTY_CM = 0;            // where the calibration is saved

enum Status : uint8_t { NORMAL = 0, WARNING = 1, CRITICAL = 2, SENSOR_FAULT = 3 };

// One logged reading. uptimeS is seconds since boot; the phone turns it into
// Malaysia time on sync: reading_time = sync_time - (uptime_now - uptimeS).
struct Reading {
  uint16_t seq;
  uint32_t uptimeS;
  uint16_t levelMm;
  uint8_t status;
};

const uint8_t LOG_CAPACITY = 40;  // the Uno only has 2 KB of RAM
Reading logBuf[LOG_CAPACITY];
uint8_t logHead = 0;  // next slot to write
uint8_t logCount = 0;
uint16_t nextSeq = 1;

LiquidCrystal_I2C *lcd = nullptr;
char lcdLines[2][17];
Servo gateServo;
bool gateClosed = false;
bool gateKnown = false;  // the position is unknown until the first reading
bool gateMoving = false;
unsigned long gateMoveStartMs = 0;

float emptyDistanceCm = 0;
float currentLevelCm = 0;
uint8_t failedReads = 0;
Status status = NORMAL;
bool hasSample = false;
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

// Measures the empty container and saves it to EEPROM.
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
    Serial.println(F("Calibration FAILED: no echo. Check TRIG/ECHO wiring and 5V/GND."));
    return;
  }
  emptyDistanceCm = sum / n;
  EEPROM.put(EEPROM_EMPTY_CM, emptyDistanceCm);
  Serial.print(F("Empty distance saved = "));
  Serial.print(emptyDistanceCm, 1);
  Serial.println(F(" cm"));
}

// Reuses the saved calibration so a restart (the servo can cause one) can't
// treat the water as the new "empty" level. Moved the sensor? Send c.
void loadCalibration() {
  float saved;
  EEPROM.get(EEPROM_EMPTY_CM, saved);
  if (saved >= 2 && saved <= 400) {  // false for a blank EEPROM
    emptyDistanceCm = saved;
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

void storeReading() {
  Reading &r = logBuf[logHead];
  r.seq = nextSeq++;
  r.uptimeS = millis() / 1000;
  r.levelMm = status == SENSOR_FAULT ? 0 : (uint16_t)(currentLevelCm * 10 + 0.5);
  r.status = status;
  logHead = (logHead + 1) % LOG_CAPACITY;
  if (logCount < LOG_CAPACITY) logCount++;  // when full, the oldest is overwritten
}

// ---------------------------------------------------------------- barrier

void moveGate(bool closed) {
  gateClosed = closed;
  gateKnown = true;
  gateServo.attach(PIN_SERVO);
  gateServo.write(closed ? GATE_CLOSED_DEG : GATE_OPEN_DEG);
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
    gateServo.detach();
    gateMoving = false;
  }
}

// ---------------------------------------------------------------- LCD

void setupLcd() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // a wiring fault must not freeze the alarm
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
  char level[6] = "--.-";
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

  // Power-on self test: each output on for a moment. The servo stays still,
  // because a restart during a flood must not open a closed barrier.
  const uint8_t outs[] = {PIN_LED_GREEN, PIN_LED_YELLOW, PIN_LED_RED, PIN_BUZZER};
  for (uint8_t pin : outs) {
    digitalWrite(pin, HIGH);
    delay(200);
    digitalWrite(pin, LOW);
  }

  Serial.println(F("Vanguard flood sensor — Maker UNO full node"));
  printHelp();
  setupLcd();
  writeLcdLine(0, "Vanguard node   ");
  writeLcdLine(1, "Starting...     ");
  loadCalibration();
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
    }
    updateGate();
    updateLcd();
  }

  if (hasSample && now - lastLogMs >= LOG_EVERY_MS) {
    lastLogMs = now;
    storeReading();
  }

  if (gateMoving) updateGate();
  updateOutputs();
}
