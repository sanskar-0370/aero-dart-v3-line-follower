# Aero-Dart V3 — Complete Wiring & Hardware Integration Guide

![Complete Electrical Schematic](images/circuit_schematic.png)

## 1. Power Distribution Stage (`+7.4V`, `+5.0V`, `+3.3V`, `GND`)

![Power Stage Wiring](images/power_stage_wiring.png)

> **Critical Safety Rule:** Never wire `GND` to the third pin of the `SS12D00G3` slide switch, and ignore the two outer metal shell tabs. Only switch the **Red (`+7.4V`)** wire using the **center inner pin** and **one adjacent inner pin**.

| Source Component & Pin | Destination Component & Pin | Voltage / Function |
| :--- | :--- | :--- |
| **2S LiPo Red 2-Pin JST** `Red (+)` | **Slide Switch** `Center Inner Pin` | Raw `+7.4V` (`8.4V` fully charged) |
| **Slide Switch** `Adjacent Inner Pin` | **5V BEC (`4R7`)** `IN+` & **TB6612FNG** `VM` | Switched `+7.4V` main power rail |
| **5V BEC (`4R7`)** `OUT+ (VO+)` | **ESP32** `VIN` (or `5V` pin) | Regulated `+5.0V` supply (verify with multimeter first) |
| **ESP32** `3V3` | **TB6612FNG** `VCC` & **QTR-8RC** `VCC + LEDON` | Clean `+3.3V` logic rail |
| **2S LiPo Red 2-Pin JST** `Black (-)` | **BEC** `IN-/OUT-`, **ESP32** `GND`, **TB6612** `GND`, **QTR** `GND` | Shared Star Common Ground (`0V`) |

## 2. TB6612FNG Motor Driver Connections

| TB6612FNG Pin | ESP32 Pin | Function |
| :--- | :--- | :--- |
| `STBY` | `GPIO 21` | Driver Enable (`HIGH` = Active) |
| `PWMA` | `GPIO 16` | Left N20 Motor Speed PWM (`20 kHz`) |
| `AIN1` / `AIN2` | `GPIO 17` / `GPIO 5` | Left N20 Motor Direction |
| `AO1` / `AO2` | **Left N20 Motor** | Swap leads if wheel spins backward |
| `PWMB` | `GPIO 4` | Right N20 Motor Speed PWM (`20 kHz`) |
| `BIN1` / `BIN2` | `GPIO 18` / `GPIO 19` | Right N20 Motor Direction |
| `BO1` / `BO2` | **Right N20 Motor** | Swap leads if wheel spins backward |

## 3. QTR-8RC Sensor Array Connections

> **ESP32 Hardware Note:** Keep **`D12` (`GPIO 12`)** completely unconnected—pulling `GPIO 12` high during boot disables the ESP32 internal flash voltage.

| QTR-8RC Pin | ESP32 Pin | Channel Role |
| :--- | :--- | :--- |
| `Sensor 1` (Far Left) | `GPIO 13` | `ADC2_CH4` |
| `Sensor 2` | `GPIO 14` | `ADC2_CH6` |
| `Sensor 3` | `GPIO 27` | `ADC2_CH7` |
| `Sensor 4` (Center-Left) | `GPIO 26` | `ADC2_CH9` |
| `Sensor 5` (Center-Right) | `GPIO 25` | `ADC2_CH8` |
| `Sensor 6` | `GPIO 33` | `ADC1_CH5` |
| `Sensor 7` | `GPIO 32` | `ADC1_CH4` |
| `Sensor 8` (Far Right) | `GPIO 23` *(or `GPIO 34` for 8-ch ADC)* | Digital / Optional ADC |
