# Calibration & PID Tuning Guide

## 1. Pre-Flight Hardware Checklist
1. Confirm the **QTR-8RC** sits **3 mm to 5 mm** above the track surface.
2. Confirm the **Slide Switch is OFF** whenever plugging the ESP32 into a laptop over USB.
3. Verify with a multimeter:
   - `VM` to `GND` = `7.2V – 8.4V` (when switch is ON)
   - `5V BEC OUT+` to `GND` = `5.0V ± 0.1V`
   - `TB6612FNG VCC` & `STBY` to `GND` = `~3.3V`

## 2. Sensor Calibration Procedure
1. Place the robot on the track with the black line centered between **Sensor 4** and **Sensor 5**.
2. Flip the main power switch **ON** (or press the ESP32 **`BOOT`** button at any time to re-calibrate).
3. The onboard blue LED (`GPIO 2`) blinks for **4 seconds** while the robot sweeps across the black line and white floor to record per-channel `Min` and `Max` voltage bounds.
4. Once calibration completes, the LED turns solid **ON** and the **500 Hz PID control loop** starts automatically.

## 3. PID Tuning Workflow
Edit lines `68–76` in `firmware/aero_dart_v3_pid/aero_dart_v3_pid.ino`:

| Parameter | Default | Tuning Tip |
| :--- | :--- | :--- |
| `BASE_SPEED_PWM` | `165` | Start at `120` during initial tuning; increase toward `180–195` once stable. |
| `MAX_SPEED_PWM` | `220` | Caps the `7.4V` 2S LiPo output to safe `~6V` levels for N20 motors. |
| `Kp` | `0.045f` | Increase until the robot tracks sharp corners aggressively with slight oscillation. |
| `Kd` | `0.300f` | Increase to damp out straightaway wobble (typically `5x – 8x` larger than `Kp`). |
| `Ki` | `0.0000f` | Keep at `0` for fast line followers to avoid integral windup on tight bends. |
| `HIGHER_VOLTAGE_ON_BLACK` | `true` | Flip to `false` if your multimeter shows voltage *dropping* on black tape vs. white paper. |
