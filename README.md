# Vanguard Flood Sensor

IoT node for **Vanguard**, an AI-assisted disaster management system for Malaysia. A low-cost water-level sensor that keeps warning people when phones have no internet.

![ESP32-S3](https://img.shields.io/badge/ESP32--S3-E7352C?logo=espressif&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino-00878F?logo=arduino&logoColor=white)
![Bluetooth LE](https://img.shields.io/badge/Bluetooth_LE-0082FC?logo=bluetooth&logoColor=white)

**Links:** [Organisation](https://github.com/vanguard-fyp) · [Backend API](https://github.com/vanguard-fyp/vanguard-backend) · [Mobile app](https://github.com/vanguard-fyp/vanguard-mobile) · [Web console](https://github.com/vanguard-fyp/vanguard-frontend)

## How it works

```
[ESP32-S3 + ultrasonic sensor] ──Bluetooth broadcast──▶ nearby phones: alarm, no internet needed
          │
          └──Wi-Fi──▶ backend API ──▶ officer dashboard (readings)

[Phone with no signal] ──Bluetooth──▶ sensor ──Wi-Fi──▶ backend ──▶ citizen SOS for officers
```

| Feature | What it does |
|---|---|
| Local siren | Warns nearby phones directly, with no server or internet |
| Direct upload | Reports readings by itself, and holds them while its connection is down |
| SOS relay | A phone with no signal reaches officers through a sensor in Bluetooth range |

Broadcasts and uploads are signed (HMAC), so phones and the backend reject fake readings.

## Hardware

| Part | Notes |
|---|---|
| ESP32-S3-DevKitC-1 N16R8 | Bluetooth LE 5 and 2.4 GHz Wi-Fi |
| HC-SR04P ultrasonic sensor | 3.3 V version. A 5 V HC-SR04 needs a 1k/2k divider on Echo |
| Red, yellow, green LEDs and an active buzzer | Status and alarm |
| Servo | Model flood barrier that closes at the critical level |
| 16x2 I2C LCD | Water level and status |

| Pin | GPIO |
|---|---|
| Trig / Echo | 4 / 5 |
| Green / yellow / red LED | 6 / 7 / 15 |
| Buzzer / servo | 16 / 18 |
| LCD SDA / SCL | 8 / 9 |

Leave GPIO 35–37 free: the board's memory uses them.

## Getting started

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/en/software) 2 with the [ESP32 board package](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html)
- Libraries: **NimBLE-Arduino** 2.x and **LiquidCrystal I2C**
- Optional: the [backend](https://github.com/vanguard-fyp/vanguard-backend) running, for uploads and SOS relay

### 1. Configure

```bash
cp esp32s3_flood_node/secrets.example.h esp32s3_flood_node/secrets.h
```

| Setting | For |
|---|---|
| `WIFI_SSID`, `WIFI_PASSWORD` | 2.4 GHz Wi-Fi |
| `BACKEND_URL` | e.g. `http://192.168.1.20:8000` on a laptop, no trailing slash |
| `UPLOAD_KEY` | Must match `IOT_UPLOAD_KEY` on the backend |

`secrets.h` is git-ignored. Left blank, the node runs without uploading.

### 2. Upload

1. Open `esp32s3_flood_node/esp32s3_flood_node.ino`.
2. Board **ESP32S3 Dev Module**, Flash Mode **QIO 80MHz**, Flash Size **16MB**, PSRAM **OPI PSRAM**.
3. Upload through the USB port labelled **UART** (or COM). If the port doesn't appear, hold BOOT, tap RST, release BOOT.

### 3. Calibrate

With the container empty, open the Serial Monitor at **115200** and send `c`.

Water levels are measured above that calibration: warning at 2 cm, critical at 4 cm (sized for a cup-of-water demo). Change `WARN_CM` and `CRITICAL_CM` for real use.

## Serial commands

| Key | Does |
|---|---|
| `h` | Help |
| `d` | Dump the event log |
| `a` | Acknowledge and clear the log |
| `c` | Recalibrate (container must be empty) |
| `p` | Print the current Bluetooth packet |
| `w` | Wi-Fi and upload status |
| `s` | SOS queue |

## Limitations

- Prototype: the ultrasonic sensor isn't weatherproof or calibrated for a real river.
- All nodes share one signing key (`HMAC_KEY` in the firmware); a real deployment needs one per node.
