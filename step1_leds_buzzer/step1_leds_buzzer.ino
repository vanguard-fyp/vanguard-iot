// Step 1 — check the LEDs and the buzzer before adding the sensor.
// Green, yellow, red light up one after another, then the buzzer beeps.
// Wiring: LED long leg -> pin, short leg -> 220 ohm -> GND. Buzzer + -> D7, - -> GND.

const uint8_t PIN_LED_GREEN = 4;
const uint8_t PIN_LED_YELLOW = 5;
const uint8_t PIN_LED_RED = 6;
const uint8_t PIN_BUZZER = 7;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  Serial.println(F("Step 1: LEDs then buzzer, repeating"));
}

void flash(uint8_t pin, const __FlashStringHelper *name) {
  Serial.println(name);
  digitalWrite(pin, HIGH);
  delay(500);
  digitalWrite(pin, LOW);
  delay(200);
}

void loop() {
  flash(PIN_LED_GREEN, F("green"));
  flash(PIN_LED_YELLOW, F("yellow"));
  flash(PIN_LED_RED, F("red"));
  flash(PIN_BUZZER, F("buzzer"));
  delay(1000);
}
