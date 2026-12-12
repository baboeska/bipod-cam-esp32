# BIPOD-CAM

![bipod-cam]

> ESP32 camera firmware designed for unattended deployments.

BIPOD-CAM captures images to SD card, streams MJPEG to multiple clients, survives network outages, maintains time across reboots, and continues recording when disconnected.

Ideal for:

- Wildlife cameras
- Farm gates
- Driveways
- Workshops
- Remote properties
- Research projects
- Edge-AI image collection

Supported hardware:

✅ AI-Thinker ESP32-CAM

✅ Seeed XIAO ESP32-S3 Sense

---

## Why BIPOD-CAM?

Most ESP32 camera projects focus on live viewing.

BIPOD-CAM focuses on surviving real-world deployments.

If Wi-Fi fails, it continues recording.

If NTP fails, image chronology is preserved.

If power is interrupted, state is recovered.

If storage fills, the ring buffer automatically manages space.

No cloud services.

No subscriptions.

No vendor lock-in.

Just a camera that keeps collecting images.

---

## Key Features

### Capture & Streaming

- Multi-client MJPEG streaming (up to 6 clients)
- Browser and VLC compatible
- Snapshot endpoint
- Manual image trigger
- JPEG integrity validation

### Reliability

- FreeRTOS task architecture
- Watchdog supervision
- Automatic recovery from failures
- Scheduled maintenance reboot
- SD card removal detection
- Automatic remount attempts

### Forensics & Provenance

- SHA-256 image hashing
- Capture provenance sidecars
- Reboot history logging
- Persistent timestamps
- Device metadata recording

### Storage

- Timelapse recording
- Safe SD-card eject
- Automatic ring-buffer cleanup
- Protected active recording folders

### Network Management

- Web-based Wi-Fi configuration
- Primary and secondary Wi-Fi profiles
- WPA3 / PMF support
- Static IP support

### Audio Event Capture (XIAO ESP32-S3 Sense)

BIPOD-CAM can use the onboard microphone to monitor ambient noise levels.

When sound exceeds a configurable RMS threshold, the firmware automatically captures and saves the latest camera image to SD card.

Features include:

- Live audio streaming
- RMS-based noise detection
- Sound-triggered image capture
- Configurable trigger threshold
- Trigger cooldown protection
- Daily trigger limits
- Fully autonomous operation

This allows the camera to automatically capture visual evidence of unexpected events, even when nobody is actively viewing the stream.

Typical uses include:

- Vehicle arrivals
- Gates opening or closing
- Workshop activity
- Wildlife movement
- Equipment operation
- Unexpected impacts or disturbances

### Tamper Response

Experimental capability to:

- Monitor extended offline periods
- Wipe stored Wi-Fi credentials
- Enter silent evidence-recording mode
- Continue image capture without network services

---

## Architecture

```text
## Architecture

```text
                    Camera
                       │
                       ▼
                 BIPOD-CAM
                       │
        ┌──────────────┼──────────────┐
        │              │              │
        ▼              ▼              ▼
    MJPEG Stream   Timelapse      Event
                    Capture     Snapshots
                                   ▲
                                   │
                         ┌─────────┴─────────┐
                         │                   │
                         ▼                   ▼
                    HTTP Trigger      Audio Trigger
                                           │
                                           ▼
                                   RMS Analysis
                                      (XIAO)
                                           
                       ▼

                BIPOD Ecosystem

                 bipod-live
                 bipod-video
                 bipod-image
```
```

---

## Example Deployment

### Farm Gate Camera

Hardware:

- XIAO ESP32-S3 Sense
- 128GB microSD
- Wi-Fi connection
- 30-second timelapse interval

Operation:

- Captures images continuously.
- Streams live MJPEG when connected.
- Records locally when offline.
- Automatically resumes network services when connectivity returns.

---

## Quick Start

Install:

```text
esp32 by Espressif Systems
```

Select your board:

```cpp
#define BOARD_AI_THINKER
```

or

```cpp
#define BOARD_XIAO_ESP32S3_SENSE
```

Configure Wi-Fi:

```cpp
const char* WIFI_SSID     = "YOUR_SSID";
const char* WIFI_PASSWORD = "YOUR_PASSWORD";
```

Enable PSRAM and upload.

Open:

```text
http://DEVICE_IP/
```

For detailed setup instructions see:

```text
docs/bipod-cam-reference.md
```

---

## HTTP Endpoints

| Endpoint | Purpose |
|-----------|----------|
| `/` | Web interface |
| `/jpg` | Snapshot |
| `/trigger` | Trigger capture |
| `/status` | JSON status |
| `/reboots` | Reboot history |
| `/wifi` | Wi-Fi management |
| `/orientation` | Camera orientation |
| `/eject` | Safe SD eject |
| `/remount` | SD remount |
| `:81/` | MJPEG stream |

---

## BIPOD Ecosystem

| Project | Purpose |
|----------|----------|
| bipod-image | Image classification |
| bipod-video | Video event extraction |
| bipod-live | Multi-camera monitoring |
| bipod-rknn | Rockchip NPU processing |
| bipod-ov | OpenVINO processing |

BIPOD-CAM provides image acquisition and streaming for the wider BIPOD ecosystem.

---

## Documentation

Detailed documentation:

```text
docs/bipod-cam-reference.md
```

Includes:

- Installation
- Board configuration
- SD-card setup
- Timekeeping
- FreeRTOS architecture
- Telemetry reference
- Wi-Fi management
- Tamper response
- Troubleshooting

---

## License

Apache License 2.0

Derived in part from:

https://github.com/Arkhipenko/esp32-cam-mjpeg-multiclient

(BSD 3-Clause)

---

## Disclaimer

BIPOD-CAM is intended for lawful and responsible use.

Users are responsible for complying with all applicable privacy, surveillance and recording laws within their jurisdiction.

Provided AS IS without warranty.
