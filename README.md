# ESP_TinyML_quadcopter_

ESP32-based coreless quadcopter firmware combining MPU6050 attitude estimation, adaptive/imitation-style flight pattern learning with NVS persistence, 25 kHz MOSFET PWM motor driving, and an AP-mode web/UDP control interface.

## Overview

This repository contains the flight and control firmware for a lightweight ESP32 quadcopter (`ESP32_Smart_Drone`). During training/recording, attitude features (`Roll`, `Pitch`, `RollRate`, `PitchRate`, `Throttle`) and motor commands are mapped into 7 flight states and stored in non-volatile memory (`Preferences` namespace `drone_ai`) so the autopilot mode can perform on-device inference without resetting learned patterns across reboots.

## Hardware Architecture

| Subsystem | Implementation & Components | Pin / Bus / Notes |
| :--- | :--- | :--- |
| **Motor Stage (M0–M3)** | 4× coreless motors driven via **AO3400** MOSFETs + Schottky flyback diodes | `GPIO 26, 4, 17, 13` (`25 kHz`, 8-bit `ledcAttach`) |
| **IMU Sensor** | **MPU6050** accelerometer/gyroscope with startup gyro bias calibration & complementary filter | I2C (`SDA=21`, `SCL=22`, `400 kHz`) |
| **Power Regulation** | **AP2112** LDO regulator with 2× `1 µF` input/output capacitors | Brownout-resistant rail for ESP32 stability |
| **Weight Reduction** | Direct through-hole soldering (no connectors or screw terminals) | Custom PCB (Altium design files; hand-etched prototype) |
| **Networking & Telemetry** | ESP32 SoftAP (`192.168.4.1`) + HTTP `WebServer` + `WiFiUDP` | SSID: `ESP32_Smart_Drone` |

> **Flight Safety Notice:** Always remove propellers during firmware flashing, IMU calibration, and bench testing. Verify MOSFET switching and failsafe/emergency-stop behavior before tethered or free flight.

## Firmware & AI Pipeline

- **Flight States (`FlightState`):** `STATE_HOVER`, `STATE_PITCH_FORWARD`, `STATE_PITCH_BACKWARD`, `STATE_ROLL_LEFT`, `STATE_ROLL_RIGHT`, `STATE_THROTTLE_UP`, `STATE_THROTTLE_DOWN`.
- **Pattern Buffer & Persistence:** Stores up to `200` `PatternExperience` entries (`state_features[5]`, `motor_action[4]`) and persists count, buffer bytes, and `model_is_trained` flag in NVS (`drone_ai`).
- **Control Modes:** Supports manual per-motor testing, joystick throttle/pitch/roll mixing, training toggle, AI autopilot (`ai_inference`), emergency stop, and memory reset.

## Web Endpoints & Interfaces

- `GET /` — Serves the RTL web UI (`ESP32 Adaptive Pattern AI`).
- `GET /arm`, `/emergency_stop` — Arming and immediate motor cutoff.
- `GET /toggle_train`, `/toggle_ai`, `/clear` — Training capture, AI autopilot toggle, and NVS buffer wipe.
- `GET /set_manual`, `/joystick`, `/status` — Manual motor control, joystick inputs, and JSON telemetry.

## Setup & Usage

1. Open the sketch in Arduino IDE with ESP32 core support (`Wire.h`, `WiFi.h`, `WebServer.h`, `WiFiUdp.h`, `Preferences.h`).
2. Keep the quadcopter level during boot so `calibrate_gyro()` estimates `gyro_bias_roll` and `gyro_bias_pitch`.
3. Connect to Wi-Fi **`ESP32_Smart_Drone`** (password: `12345678`) and open **`http://192.168.4.1`**.

## Repository Structure

- Firmware sketch (e.g., `codeai.csv` / `.ino` export) containing IMU fusion, pattern buffer, NVS persistence, web/UDP handlers, and `ledc` PWM output.
- Add Altium schematic/PCB exports, bench photos, and flight logs to the repository for complete hardware traceability.
