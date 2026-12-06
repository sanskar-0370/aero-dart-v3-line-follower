/**
 * QTR-8RC Hardware Diagnostic Tool for ESP32 (Aero-Dart V3)
 * Reads live 12-bit analog voltage (0.00V - 3.30V) on QTR pins to verify sensor contrast.
 */
#include <Arduino.h>

constexpr uint8_t NUM_SENSORS = 8;
const uint8_t QTR_PINS[NUM_SENSORS] = {13, 14, 27, 26, 25, 33, 32, 23};

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(QTR_PINS[i], INPUT);
  }
  delay(400);
  Serial.println(F("\n=== AERO-DART V3: QTR SENSOR VOLTAGE DIAGNOSTIC ==="));
  Serial.println(F("Hold sensor 3-5mm over white paper and black tape.\n"));
}

void loop() {
  Serial.print(F("Volts: "));
  for (uint8_t i = 0; i < 7; i++) {
    float v = (analogRead(QTR_PINS[i]) * 3.30f) / 4095.0f;
    Serial.printf("S%u:%.2fV  ", i + 1, v);
  }
  Serial.printf("S8(D23):%s\n", digitalRead(QTR_PINS[7]) ? "HIGH" : "LOW ");
  delay(150);
}
