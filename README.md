# Aero-Dart V3 — High-Speed ESP32 PID Line Follower Robot

![Platform](https://img.shields.io/badge/MCU-ESP32%20(240%20MHz)-0284C7?style=flat-square)
![Driver](https://img.shields.io/badge/Motor%20Driver-TB6612FNG-7C3AED?style=flat-square)
![Sensor](https://img.shields.io/badge/Sensor-QTR--8RC%20IR%20Array-0D9488?style=flat-square)
![Power](https://img.shields.io/badge/Battery-2S%207.4V%2070C%20LiPo-EA580C?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-1E293B?style=flat-square)

**Aero-Dart V3** is a lightweight, custom 3D-printed high-speed line follower robot built around an **ESP32**, **8-channel QTR-8RC IR reflectance array**, **TB6612FNG MOSFET motor driver**, and **6V 600 RPM N20 micro metal gear motors** powered by a **CNHL 350mAh 7.4V 2S 70C LiPo battery**.

---

## Key Features
- **Aero-Dart V3 Low-Inertia Chassis (`15.0 cm × 12.7 cm`):** Smooth curved front crescent sensor arch with a `3.0 cm` narrow central spine and rear-biased battery placement over the N20 drive axle for maximum cornering traction.
- **Dual-Rail Isolated Power Stage:** Separates high-current `+7.4V` motor drive (`TB6612FNG VM`) from the regulated `+5.0V` (`4R7` 5V 3A BEC buck converter) and `+3.3V` logic rails over a shared star ground bus.
- **500 Hz Closed-Loop PID Firmware:** Direct 12-bit ESP32 ADC voltage reading (`analogRead`), continuous auto-expanding sensor calibration, `20 kHz` ultrasonic motor PWM, and inner-wheel reverse braking for tight hairpin turns.
- **Live Serial Monitor Telemetry:** Real-time ASCII track visualizer (`[...##...]`), line position (`0–7000`), per-channel voltage readouts, and one-button re-calibration via the ESP32 `BOOT` button.

---

## Chassis Blueprint & Electrical Schematic

### 1:1 Aero-Dart V3 Chassis Layout
![Aero-Dart V3 Chassis Blueprint](docs/images/chassis_blueprint.jpg)

### Complete Unified Electrical Circuit Diagram
![Complete Electrical Circuit Diagram](docs/images/circuit_schematic.png)

*(See [`docs/WIRING_GUIDE.md`](docs/WIRING_GUIDE.md) for the full pin-to-pin wiring tables and [`docs/images/power_stage_wiring.png`](docs/images/power_stage_wiring.png) for the close-up 2S LiPo + Switch + 5V BEC power stage.)*

---

## Repository Structure

```text
aero-dart-v3-line-follower/
├── README.md                                        # Project overview & quick start
├── LICENSE                                          # MIT License
├── .gitignore                                       # Arduino/PlatformIO/CAD ignores
├── docs/
│   ├── BOM.csv                                      # Full Bill of Materials (quantities & INR cost)
│   ├── WIRING_GUIDE.md                              # Complete pin-to-pin tables & safety rules
│   ├── CALIBRATION_AND_TUNING.md                    # Calibration steps & PID tuning guide
│   └── images/                                      # Blueprint, schematics, & hardware photos
├── firmware/
│   ├── aero_dart_v3_pid/
│   │   └── aero_dart_v3_pid.ino                     # Main 500 Hz ESP32 PID line-follower sketch
│   └── diagnostics/
│       └── qtr8rc_diagnostic_tool/
│           └── qtr8rc_diagnostic_tool.ino           # Standalone sensor voltage bench-test sketch
└── hardware/
    └── cad/                                         # 3D-printable chassis STL/STEP files
```

---

## Bill of Materials (Summary)

| Component | Qty | Role |
| :--- | :---: | :--- |
| **ESP32 Development Board** | 1 | 240 MHz dual-core MCU running 500 Hz PID loop |
| **QTR-8RC Reflectance IR Array** | 1 | 8-channel front line sensor (`3–5 mm` ground clearance) |
| **TB6612FNG Dual Motor Driver** | 1 | Low-dropout MOSFET H-Bridge (`1.2A` cont. / `3.2A` peak) |
| **N20 6V 600 RPM Micro Metal Gear Motor** | 2 | Differential rear drive with brackets & D-shaft traction wheels |
| **CNHL MiniStar 350mAh 7.4V 2S 70C LiPo** | 1 | Compact rear-mounted high-discharge power pack |
| **DC-DC 5V 3A BEC Buck Module (`4R7`)** | 1 | Steps `7.4V–8.4V` LiPo down to regulated `5.0V` for ESP32 `VIN` |
| **3mm SS12D00G3 Toggle Switch + Female JST** | 1 | Main positive-rail power cutoff switch & battery harness |

Full itemized pricing is available in [`docs/BOM.csv`](docs/BOM.csv).

---

## Quick Start (Arduino IDE)

1. **Install ESP32 Board Support:** In Arduino IDE (`File → Preferences`), add the Espressif board manager URL and install **`esp32` by Espressif Systems** (`v2.x` or `v3.x`).
2. **Open the Firmware:** Open `firmware/aero_dart_v3_pid/aero_dart_v3_pid.ino`.
3. **Select Board & Port:** Choose **`ESP32 Dev Module`** and your active `COM` port.
4. **Upload Safely:** Turn the robot's **slide switch OFF** before plugging in USB, then click **Upload**. *(Hold the ESP32 `BOOT` button if `Connecting...` appears.)*
5. **Calibrate & Run:** Unplug USB, place the robot centered over the black track line, flip the slide switch **ON**, and let the 4-second auto-sweep calibration run.

For detailed troubleshooting and PID tuning steps, see [`docs/CALIBRATION_AND_TUNING.md`](docs/CALIBRATION_AND_TUNING.md).

---

## Author
Built by **Sanskar** ([@sanskar-0370](https://github.com/sanskar-0370)).
