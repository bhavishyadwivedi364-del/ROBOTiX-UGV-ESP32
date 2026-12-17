# ROBOTiX UGV — ESP32 Web & Bluetooth Controller

Updated repository based on the latest ESP32 source (`code_1.docx`). The older ESP8266/NodeMCU sketch is **not** the active firmware in this repository.

## Features

- **Wi-Fi web dashboard:** joystick drive, three operating modes, speed presets, live status and emergency stop.
- **Bluetooth Classic control:** serial commands for driving, mode selection and speed selection.
- **Smart Avoid:** HC-SR04 distance sensing with an SG90 scanning servo.
- **Line Follow:** one analog and one digital IR sensor.
- **Safety timeout:** manual Wi-Fi commands stop if fresh commands are not received within 700 ms.
- Shared PWM speed presets: 30%, 50%, 70%, and 100%.

## Hardware / board target

- Original/classic ESP32 with Bluetooth Classic support (not ESP32-S2/C3; verify the exact board before upload).
- L298N dual H-bridge; both enable inputs share GPIO14.
- Two DC drive motors.
- SG90-compatible scan servo.
- HC-SR04 ultrasonic sensor.
- Two IR line sensors.

## Repository layout

```text
firmware/ESP32/ROBOTiX_UGV_ESP32.ino  Main ESP32 firmware; dashboard embedded in PROGMEM
dashboard/index.html                  Extracted standalone copy of the embedded dashboard
documentation/                         Architecture and upload checklist
hardware/                              Wiring reference and electrical cautions
media/                                 Add project photos, screenshots and demo videos
```

## Quick start

1. Install Arduino IDE and the **Arduino-ESP32 3.x** board package.
2. Select a classic ESP32 board with Bluetooth Classic support.
3. Open `firmware/ESP32/ROBOTiX_UGV_ESP32.ino`.
4. Set your own Wi-Fi AP name/password in `AP_SSID` and `AP_PASSWORD` before flashing. The repository uses placeholders instead of publishing credentials.
5. Confirm the wiring in `hardware/README.md`; especially level-shift the HC-SR04 Echo output to 3.3 V.
6. Upload the sketch. Connect a phone/laptop to the ESP32 access point and open `http://192.168.4.1`.
7. For Bluetooth, pair with `ESP_Robot_BT` and send the single-character commands listed below.

## Bluetooth command reference

| Command | Action |
|---|---|
| `F`, `B` | Forward, backward |
| `L`, `R` | Pivot left, pivot right |
| `G`, `I` | Forward-left, forward-right |
| `H`, `J` | Backward-left, backward-right |
| `S` | Stop |
| `M` | Manual/remote mode |
| `A` | Smart Avoid mode |
| `T` | Line Follow mode |
| `1`, `2`, `3`, `4` | Select 30%, 50%, 70%, 100% speed |

Use a Bluetooth Classic serial-terminal app. Commands are single characters; line endings are ignored.

## Web API

The dashboard is served by the ESP32 itself. Its API routes are:

- `GET /api/status`
- `GET /api/cmd?move=forward|backward|left|right|forward-left|forward-right|backward-left|backward-right|stop`
- `GET /api/mode?mode=remote|avoid|line`
- `GET /api/speed?value=30|50|70|100`
- `GET /api/stop`

## Important notes

- The current firmware uses ESP32 GPIO numbering, **not NodeMCU D-pin labels**.
- GPIO19 receives the ultrasonic Echo signal and must never receive 5 V directly.
- GPIO34 is input-only and is used for the analog IR sensor; GPIO35 is input-only and is used for the digital IR sensor.
- GPIO14 drives both L298N enable pins, so both motors share one speed setting.
- The firmware's obstacle logic treats a missing ultrasonic echo as an open path. Test sensor range and fail-safe behavior before running unattended.
- Test with drive wheels raised, at the 30% preset, and keep access to the physical power switch.
- This package has been organized from the supplied source. It has **not** been compiled with the Arduino toolchain or physically tested here.

---


---

## Hardware Gallery

### Front View – UGV Assembly

![ROBOTiX UGV Front View](https://raw.githubusercontent.com/bhavishyadwivedi364-del/ROBOTiX-UGV-ESP32/main/media/images/ugv-front-view.webp.jpg)

The front assembly features an ultrasonic distance sensor
and IR sensor modules for obstacle detection and line following.

### Electronics and Wiring

![ROBOTiX UGV Electronics](https://raw.githubusercontent.com/bhavishyadwivedi364-del/ROBOTiX-UGV-ESP32/main/media/images/ugv-electronics-view.webp.jpg)

The electronics assembly integrates the ESP32 controller,
motor driver, breadboard connections and supporting circuitry.


---

## Dashboard Preview

The ROBOTiX UGV provides a web-based control interface
for manual driving, autonomous obstacle avoidance,
line following and motor speed selection.

### Dashboard Overview

![Dashboard Overview](media/screenshots/dashboard-overview.webp)

### Operating Modes and Speed Control

![Modes and Speed](media/screenshots/dashboard-modes-and-speed.webp)

### Manual Joystick Control

![Joystick Control](media/screenshots/dashboard-manual-control.webp)

