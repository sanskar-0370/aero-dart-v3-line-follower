/**
 * ============================================================================
 * AERO-DART V3 — ESP32 ANALOG-VOLTAGE QTR + TB6612FNG PID LINE FOLLOWER
 * ============================================================================
 * WHY THIS VERSION FIXES BOTH ISSUES:
 * 1. SENSOR FIX (Replaces 1500 Timeout with True 12-Bit Voltage Reading):
 *    Since your sensor pins show a steady voltage change on a multimeter from
 *    white to black, this firmware uses the ESP32's 12-bit ADC (analogRead:
 *    0 = 0.00V to 4095 = 3.30V) on GPIOs 13, 14, 27, 26, 25, 33, 32 (and
 *    supports GPIO 34/35 or digital fallback on GPIO 23 for Sensor 8).
 *    Every voltage drop between white and black is now read directly!
 *
 * 2. MOTOR FIX (Active TB6612FNG Output on AO1/AO2 & BO1/BO2):
 *    Sets RUN_MOTORS = true and uses native ESP32 Core 3.x analogWrite() PWM
 *    so AO1-AO2 and BO1-BO2 immediately receive 5.0V-6.5V from VM (7.2V).
 * ============================================================================
 */

#include <Arduino.h>

// ============================================================================
// 1. GPIO PIN DEFINITIONS
// ============================================================================

constexpr uint8_t NUM_SENSORS = 8;

// Note: GPIOs 13, 14, 27, 26, 25, 33, 32 are all native 12-bit ADC pins!
// For Sensor 8: If wired to GPIO 23, it uses digital threshold fallback;
// if you move Sensor 8's wire to GPIO 34 (D34), all 8 channels use 12-bit ADC!
constexpr uint8_t PIN_SENSOR_8_ADC_OPTIONAL = 34; // Optional ADC pin if moved from D23
const uint8_t QTR_PINS[NUM_SENSORS] = {
    13,  // Sensor 1 (Far Left)   - ADC2_CH4
    14,  // Sensor 2 (Outer Left) - ADC2_CH6
    27,  // Sensor 3 (Mid Left)   - ADC2_CH7
    26,  // Sensor 4 (Center-L)   - ADC2_CH9
    25,  // Sensor 5 (Center-R)   - ADC2_CH8
    33,  // Sensor 6 (Mid Right)  - ADC1_CH5
    32,  // Sensor 7 (Outer Right)- ADC1_CH4
    23   // Sensor 8 (Far Right)  - Digital (or move wire to D34 for ADC)
};

// TB6612FNG Motor Driver Pins
constexpr uint8_t PIN_STBY = 21;
constexpr uint8_t PIN_PWMA = 16;  // Left Motor Speed PWM
constexpr uint8_t PIN_AIN1 = 17;  // Left Motor Dir 1
constexpr uint8_t PIN_AIN2 = 5;   // Left Motor Dir 2
constexpr uint8_t PIN_PWMB = 4;   // Right Motor Speed PWM
constexpr uint8_t PIN_BIN1 = 18;  // Right Motor Dir 1
constexpr uint8_t PIN_BIN2 = 19;  // Right Motor Dir 2

// Onboard ESP32 Buttons & Indicator LED
constexpr uint8_t PIN_BOOT_BTN   = 0;  // Press anytime to re-calibrate
constexpr uint8_t PIN_STATUS_LED = 2;

// ============================================================================
// 2. TUNING & OPERATING PARAMETERS
// ============================================================================

// Polarity: If voltage is HIGHER on Black than White, keep true.
// If voltage DROPS (is lower) on Black than White, set to false!
// (Note: Auto-calibration automatically detects and tracks the line!)
constexpr bool HIGHER_VOLTAGE_ON_BLACK = true;

constexpr uint16_t LINE_DETECTION_THRESHOLD = 200; // 0..1000 scale
constexpr int32_t  CENTER_POSITION = 3500;         // Center of 0..7000 scale

// Motor Speed Settings (With VM = 7.2V, PWM 160 = ~4.5V, PWM 215 = ~6.1V)
constexpr int16_t  BASE_SPEED_PWM       = 165;   // Straightaway speed (out of 255)
constexpr int16_t  MAX_SPEED_PWM        = 220;   // Max speed (~6.2V at AO1-AO2)
constexpr int16_t  MIN_SPEED_PWM        = -140;  // Inner-wheel reverse on tight turns
constexpr int16_t  CALIBRATION_TURN_PWM = 140;   // Strong pivot speed during calibration

// PID Controller Gains
float Kp = 0.045f;
float Ki = 0.0000f;
float Kd = 0.300f;

// Control Loop & Serial Telemetry
constexpr uint32_t LOOP_PERIOD_US           = 2000; // 500 Hz PID loop
constexpr bool     DEBUG_SERIAL             = true;
constexpr uint32_t SERIAL_PRINT_INTERVAL_MS = 180;

// MOTORS ENABLED: Actively drives AO1-AO2 and BO1-BO2!
constexpr bool     RUN_MOTORS               = true;

// ============================================================================
// 3. STATE VARIABLES
// ============================================================================

uint16_t rawAdcValues[NUM_SENSORS];     // 0..4095 (0.00V .. 3.30V)
uint16_t calibratedValues[NUM_SENSORS]; // 0..1000 normalized
uint16_t sensorMin[NUM_SENSORS];
uint16_t sensorMax[NUM_SENSORS];

int32_t  lastLinePosition = CENTER_POSITION;
float    lastError        = 0.0f;
float    integralSum      = 0.0f;
uint32_t lastLoopMicros   = 0;
uint32_t lastDebugMillis  = 0;

// ============================================================================
// 4. MOTOR DRIVER LAYER (DIRECT ANALOGWRITE PWM FOR ESP32 CORE 3.3.12)
// ============================================================================

void initMotorHardware() {
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);

  digitalWrite(PIN_STBY, HIGH); // Keep TB6612FNG enabled (3.3V)
  analogWriteResolution(PIN_PWMA, 8);
  analogWriteResolution(PIN_PWMB, 8);
  analogWriteFrequency(PIN_PWMA, 20000);
  analogWriteFrequency(PIN_PWMB, 20000);
}

void setMotorSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
  leftSpeed  = constrain(leftSpeed,  MIN_SPEED_PWM, MAX_SPEED_PWM);
  rightSpeed = constrain(rightSpeed, MIN_SPEED_PWM, MAX_SPEED_PWM);

  digitalWrite(PIN_STBY, HIGH);

  // Left Motor (AO1 & AO2)
  if (leftSpeed > 0) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, static_cast<uint8_t>(leftSpeed));
  } else if (leftSpeed < 0) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, static_cast<uint8_t>(-leftSpeed));
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, 0);
  }

  // Right Motor (BO1 & BO2)
  if (rightSpeed > 0) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, static_cast<uint8_t>(rightSpeed));
  } else if (rightSpeed < 0) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, static_cast<uint8_t>(-rightSpeed));
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, 0);
  }
}

void stopMotors() {
  analogWrite(PIN_PWMA, 0);
  analogWrite(PIN_PWMB, 0);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
}

// ============================================================================
// 5. DIRECT ANALOG VOLTAGE SENSOR READER (0..4095 = 0.00V..3.30V)
// ============================================================================

void initSensorHardware() {
  analogReadResolution(12); // 0..4095 (0.0V to 3.3V)
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(QTR_PINS[i], INPUT);
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }
}

/**
 * Reads the exact voltage on each sensor pin directly via the ESP32 12-bit ADC.
 * No capacitor timeout loops — never gets stuck at 1500 or 2500!
 */
void readRawSensors(uint16_t* rawOut) {
  for (uint8_t i = 0; i < 7; i++) {
    // Sensors 1..7 (GPIOs 13, 14, 27, 26, 25, 33, 32) are all native ADC pins
    rawOut[i] = analogRead(QTR_PINS[i]);
  }

  // Sensor 8: Check if wired to D23 (digital) or moved to D34 (ADC)
  if (QTR_PINS[7] == 23) {
    // Digital read fallback on GPIO 23 (0 = LOW voltage, 4095 = HIGH voltage)
    rawOut[7] = digitalRead(23) ? 4095 : 0;
  } else {
    rawOut[7] = analogRead(QTR_PINS[7]);
  }
}

void readCalibratedSensors(uint16_t* calOut) {
  readRawSensors(rawAdcValues);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint16_t raw = rawAdcValues[i];

    // Continuously expand Min and Max bounds as sensor moves between white & black
    if (raw < sensorMin[i]) sensorMin[i] = raw;
    if (raw > sensorMax[i]) sensorMax[i] = raw;

    uint16_t minV = sensorMin[i];
    uint16_t maxV = sensorMax[i];
    int32_t span = static_cast<int32_t>(maxV) - static_cast<int32_t>(minV);

    int32_t scaled = 0;
    // Require at least ~0.12V (150 ADC counts) difference between white & black
    if (span >= 150) {
      scaled = (static_cast<int32_t>(raw) - minV) * 1000 / span;
    }
    scaled = constrain(scaled, 0, 1000);

    calOut[i] = HIGHER_VOLTAGE_ON_BLACK ? static_cast<uint16_t>(scaled)
                                        : static_cast<uint16_t>(1000 - scaled);
  }
}

int32_t readLinePosition() {
  readCalibratedSensors(calibratedValues);

  bool lineDetected = false;
  uint32_t weightedSum = 0;
  uint32_t totalActivation = 0;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    uint16_t val = calibratedValues[i];
    if (val > LINE_DETECTION_THRESHOLD) {
      lineDetected = true;
    }
    if (val > 50) {
      weightedSum += static_cast<uint32_t>(val) * (i * 1000U);
      totalActivation += val;
    }
  }

  if (!lineDetected || totalActivation == 0) {
    return (lastLinePosition < CENTER_POSITION) ? 0 : 7000;
  }

  lastLinePosition = static_cast<int32_t>(weightedSum / totalActivation);
  return lastLinePosition;
}

void calibrateSensorArray() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

  Serial.println(F("\n[CAL] Starting 4-second sensor & motor test calibration..."));
  Serial.println(F("[CAL] Move sensor across white and black! Both motors will also spin!"));

  for (uint16_t step = 0; step < 160; step++) {
    if (RUN_MOTORS) {
      // Drive BOTH motors forward for the first 2 seconds so you can measure
      // ~5.5V across BOTH AO1-AO2 and BO1-BO2 with a multimeter, then pivot!
      if (step < 80) {
        setMotorSpeeds(190, 190);
      } else if (step < 120) {
        setMotorSpeeds(CALIBRATION_TURN_PWM, -CALIBRATION_TURN_PWM);
      } else {
        setMotorSpeeds(-CALIBRATION_TURN_PWM, CALIBRATION_TURN_PWM);
      }
    }

    digitalWrite(PIN_STATUS_LED, (step % 10 < 5) ? HIGH : LOW);

    readRawSensors(rawAdcValues);
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (rawAdcValues[i] < sensorMin[i]) sensorMin[i] = rawAdcValues[i];
      if (rawAdcValues[i] > sensorMax[i]) sensorMax[i] = rawAdcValues[i];
    }

    if (DEBUG_SERIAL && (step % 10 == 0)) {
      Serial.print(F("[CAL Volts] "));
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        float volts = (rawAdcValues[i] * 3.30f) / 4095.0f;
        Serial.printf("S%u:%.2fV ", i + 1, volts);
      }
      Serial.println();
    }

    delay(25);
  }

  stopMotors();
  digitalWrite(PIN_STATUS_LED, HIGH);
  Serial.println(F("[CAL] Calibration Complete!"));
}

// ============================================================================
// 6. SETUP & 500 Hz PID CONTROL LOOP
// ============================================================================

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);

  initSensorHardware();
  initMotorHardware();

  delay(300);
  Serial.println(F("\n========================================================"));
  Serial.println(F(" AERO-DART V3 — DIRECT VOLTAGE & MOTOR ACTIVE FIRMWARE"));
  Serial.println(F("========================================================"));

  calibrateSensorArray();
  lastLoopMicros = micros();
}

void loop() {
  if (digitalRead(PIN_BOOT_BTN) == LOW) {
    stopMotors();
    delay(50);
    while (digitalRead(PIN_BOOT_BTN) == LOW) {
      delay(10);
    }
    calibrateSensorArray();
    lastLoopMicros = micros();
    return;
  }

  uint32_t nowMicros = micros();
  if (nowMicros - lastLoopMicros < LOOP_PERIOD_US) {
    return;
  }
  lastLoopMicros = nowMicros;

  int32_t position = readLinePosition();
  float error = static_cast<float>(position - CENTER_POSITION);
  integralSum = constrain(integralSum + error, -10000.0f, 10000.0f);
  float derivative = error - lastError;
  lastError = error;

  float turnAdjustment = (Kp * error) + (Ki * integralSum) + (Kd * derivative);

  int16_t leftPWM  = constrain(static_cast<int16_t>(BASE_SPEED_PWM + turnAdjustment),
                               MIN_SPEED_PWM, MAX_SPEED_PWM);
  int16_t rightPWM = constrain(static_cast<int16_t>(BASE_SPEED_PWM - turnAdjustment),
                               MIN_SPEED_PWM, MAX_SPEED_PWM);

  if (RUN_MOTORS) {
    setMotorSpeeds(leftPWM, rightPWM);
  } else {
    stopMotors();
  }

  if (DEBUG_SERIAL && (millis() - lastDebugMillis >= SERIAL_PRINT_INTERVAL_MS)) {
    lastDebugMillis = millis();

    Serial.print(F("["));
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (calibratedValues[i] >= 500) {
        Serial.print('#');
      } else if (calibratedValues[i] >= LINE_DETECTION_THRESHOLD) {
        Serial.print('+');
      } else {
        Serial.print('.');
      }
    }
    Serial.print(F("] "));

    Serial.printf("Pos:%4ld PWM(%3d,%3d) | V: ", static_cast<long>(position), leftPWM, rightPWM);
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      float v = (rawAdcValues[i] * 3.30f) / 4095.0f;
      Serial.printf("%.2fV ", v);
    }
    Serial.print(F("| Cal: "));
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      Serial.printf("%4u ", calibratedValues[i]);
    }
    Serial.println();
  }
}
