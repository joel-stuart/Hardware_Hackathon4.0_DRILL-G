# DrillGuard v4 — Hardware Hackathon 4.0

Real-time drill bit wear, RMS vibration, alignment tilt, and current-monitored relay interlock built on an **ESP32-C3 (Glyph-C3)** with an **MPU-6500/6050 IMU**, **128×64 SSD1306 OLED**, **16-LED WS2812B/NeoPixel ring**, **ACS712-style current sense (`GPIO0`)**, **active-high relay (`GPIO6`)**, and **buzzer (`GPIO7`)**.

## Demo Video
- 1–2 min walkthrough: `ADD_YOUR_DEMO_VIDEO_LINK_HERE`
- Reference format: `https://youtube.com/shorts/IvPzQJtVQR0?si=fV17nOlihtBYGSue`

## Problem Statement & Target Users
- **Problem:** Crooked drilling, stalls/jams, and worn drill bits snap fasteners, overheat workpieces, and waste time because wear and alignment drift are usually caught only after failure.
- **Target Users:** Workshop fabricators, makers, and technicians doing handheld or bench drilling who need glanceable alignment, current/jam protection, and wear feedback.

## What We Built & Completed
- **DrillGuard v4 Firmware (Active Sketch):**
  - 200 Hz sampling loop for IMU tilt/vibration and current monitoring (`analogReadMilliVolts` with 200-sample startup zeroing while relay is OFF).
  - Relay interlock and latched faults (`F_JAM`, `F_TILT`, `F_REPLACE`) that open `PIN_RELAY` and disarm on fault.
  - Buzzer escalation tied to faults, tilt alarms, warning tilt (`tiltWarn`), and red LED states (`ringHasRed`).
  - 4-page OLED UI (`MAIN`, `BIT`, `VIB`, `CURR`) with page indicator dots, fault screen override, toast pop-ups, and 15 s auto-return to `MAIN`.
  - 16-LED NeoPixel ring feedback with `ANCHOR_IDX`, `ARMED_IDX`, `RING_OFFSET_IDX`, `RING_CCW`, red warning floater, and full-ring red blinking on alarm/fault.
  - Flash persistence (`Preferences`) for `sideZero`, `frontZero`, `health`, and `runs`.
  - `TEST_MODE` serial diagnostics (`b` = 1 s buzzer, `r` = toggle relay, `z` = raw ADC/zero/amps).
- **Hardware Bring-Up & PCB Integration:**
  - Custom PCB soldered and brought up in stages (continuity/shorts check, buck converter output check, MCU/I2C scan, OLED, buttons, buzzer, relay isolation).
  - Orientation mapping and `BtnEvent` prototype ordering resolved during Arduino IDE iteration.
- **Hackathon Submission Package:**
  - Repository structure, live demo script, and documentation prepared for `Hardware_Hackathon4.0_<projectname>`.

## Hardware, Wiring & Pinout (Current v4 Sketch)
- **MCU:** ESP32-C3 (Glyph-C3) — Arduino IDE with **USB CDC On Boot: Enabled**
- **I2C Bus:** `SDA` = `GPIO4`, `SCL` = `GPIO5` (400 kHz)
  - OLED: `SSD1306` at `0x3C`
  - IMU: `MPU-6500 / MPU-6050` at `0x68` / `0x69` (`±4 g`)
- **NeoPixel Ring:** `PIN_RING_DIN` = `GPIO1` (`LED_COUNT = 16`, `ANCHOR_IDX = 12`, `RING_OFFSET_IDX = 0`, `RING_CCW = 1`, `ARMED_IDX = 0`)
- **Current Sense ADC:** `PIN_CURR_ADC` = `GPIO0` (`ADC_11db`, `AMPS_PER_MV = 0.0108f`, `I_ON = 0.15f`, `I_MAX = 1.50f`)
- **Outputs:** `PIN_RELAY` = `GPIO6` (active-high), `PIN_BUZZ` = `GPIO7` (active-high)
- **Buttons (active-low to GND):**
  - `CAL` → `GPIO9` (BOOT strap pin: do not hold at power-up; short = calibrate level or clear `JAM`/`TILT`, long 1.5 s = new bit / clear `REPLACE`)
  - `CYCLE` → `GPIO3` (short = next page, long 1 s = `MAIN`)
  - **Combo (both held 1 s):** Arm / Disarm (`relay ON/OFF`)

## Build & Flash Instructions
1. Open the DrillGuard v4 `.ino` sketch in Arduino IDE.
2. Install **Adafruit GFX**, **Adafruit SSD1306**, and **Adafruit NeoPixel**.
3. Select your ESP32-C3 board and set **USB CDC On Boot: Enabled**.
4. Keep **motor power physically disconnected** for initial flashing and verification.
5. Verify `PIN_RING_DIN` (`GPIO1` vs `GPIO10` if your `D1` net maps elsewhere) and `AMPS_PER_MV` against your PCB/sensor before live load tests.
6. Compile, upload, open Serial Monitor at `115200` baud, and set `TEST_MODE` to `0` once bench checks pass.

## Repository Links & Deliverables
- **Firmware:** `firmware/DrillGuard_v4/` (main `.ino` sketch; optional `MotorCtrl.h` if kept)
- **FirmGen Export:** `firmware/firmgen/` (`Export Chat` file)
- **FirmGen Task & Iteration Screenshots:** `media/firmgen_tasks/`
- **PCB & Gerbers:** `pcb/gerbers/` (plus KiCad/Altium sources if uploaded) | Public Project URL (EasyEDA / CircuitSpell): `ADD_PUBLIC_PCB_LINK_HERE`
- **3D / CAD Files:** `cad/` (`.STL` files provided; `.STEP` if exported)
- **Photos (4–6 + Team Group Photo):** `media/photos/`

## Current Limitations & Safety Notes
- Mechanical relay and ADC filtering are **not** fast short-circuit protection; relay OFF does not guarantee contact opening or instant motor stop.
- Tune `AMPS_PER_MV`, `I_MAX`, `MOTOR_OFF_HOLD_MS`, and vibration wear ratios on your actual drill/supply setup.
