// Step 2 — check the HC-SR04 on its own.
// Prints the distance to whatever is in front of the sensor, twice a second.
// Move your hand closer/farther: the number should follow it.
// Wiring: VCC -> 5V, GND -> GND, TRIG -> D9, ECHO -> D10.

const uint8_t PIN_TRIG = 9;
const uint8_t PIN_ECHO = 10;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  Serial.println(F("Step 2: HC-SR04 distance test"));
}

void loop() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long us = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (us == 0) {
    Serial.println(F("no echo: check wiring, or nothing within ~5 m"));
  } else {
    Serial.print(F("distance_cm:"));
    Serial.println(us / 58.0, 1);
  }
  delay(500);
}
