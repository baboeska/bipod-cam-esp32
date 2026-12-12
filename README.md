# BIPOD-CAM

![bipod-cam](https://github.com/user-attachments/assets/eb52990d-6c26-4d07-9b8a-bf34c2a8066f)

> ⚠️ EXPERIMENTAL / IN DEVELOPMENT
>
> BIPOD-CAM is designed for unattended camera deployments where reliability matters more than features. It is actively developed and may change between releases. Use at your own risk.

## What is BIPOD-CAM?

BIPOD-CAM is a resilient ESP32 camera firmware for unattended image capture, live streaming and edge-AI workflows.

Unlike most ESP32 camera projects that focus solely on viewing a live stream, BIPOD-CAM is designed to keep recording through network outages, reboots, SD card events and long-term unattended operation.

Key goals:

- Capture first, network second.
- Continue operating when disconnected.
- Preserve image history and timestamps.
- Minimize data loss during failures.
- Provide useful diagnostics and forensic metadata.
- Integrate with the wider BIPOD ecosystem.

Supported hardware:

- AI-Thinker ESP32-CAM
- Seeed XIAO ESP32-S3 Sense

---

## Features

### Capture & Streaming

- Multi-client MJPEG streaming (up to 6 clients)
- Live browser and VLC viewing
- Snapshot endpoint
- Manual snapshot trigger
- JPEG integrity validation
- PSRAM frame buffering
- Independent client handling to prevent slow viewers affecting others

### Timelapse Recording

- Configurable SD-card timelapse capture
- Date-based image storage
- Automatic unsynced fallback folders
- Safe write-then-rename workflow
- Automatic cleanup of orphaned temporary files

### Reliability

- FreeRTOS task-based architecture
- Watchdog supervision
- Automatic camera recovery
- Scheduled maintenance reboot
- SD card removal detection
- Automatic SD remount attempts
- Persistent state recovery after reboot

### Storage Management

- Safe SD eject from web interface
- Manual remount support
- Automatic ring-buffer cleanup
- Active recording folders protected
- Low-space recovery

### Time Management

- NTP synchronization
- Persistent time recovery
- Reboot history tracking
- Boot counters
- Time estimation during outages

### Network Management

- Web-based Wi-Fi configuration
- Primary and secondary Wi-Fi profiles
- Automatic fallback connection attempts
- Optional static IP support
- WPA3/PMF support
- Wi-Fi credentials stored in NVS

### Forensics & Provenance

- SHA-256 hashing of captured images
- XMP provenance sidecars
- Capture metadata recording
- Device metadata recording
- Reboot history logging
- Persistent capture state

### Audio Event Capture (XIAO ESP32-S3 Sense)

- Live audio stream
- RMS-based noise detection
- Audio-triggered snapshots
- Cooldown protection
- Daily trigger limits

### Tamper Response

Experimental dead-man's-switch functionality:

- Tracks last successful network contact
- Detects extended offline periods
- Optional credential wipe capability
- Silent evidence-recording mode
- Continued capture without network services

By default this feature operates in dry-run mode and does not erase credentials.

---

## Typical Uses

- Wildlife monitoring
- Farm gates
- Driveways
- Workshops
- Equipment sheds
- Remote properties
- Construction sites
- Research projects
- Edge-AI image acquisition
- Low-cost network camera deployments

---

## BIPOD Ecosystem

BIPOD-CAM acts as the image acquisition layer for the wider BIPOD platform.

| Project | Purpose |
|----------|----------|
| **bipod-image** | Image classification and sorting |
| **bipod-video** | Video event extraction |
| **bipod-live** | Multi-camera recording and event management |
| **bipod-rknn** | Rockchip NPU inference |
| **bipod-ov** | OpenVINO image and video processing |

BIPOD-CAM supplies live MJPEG streams and captured images to downstream AI analysis systems.

---

## Quick Start

### 1. Install ESP32 Support

Add the ESP32 board URL to Arduino IDE:

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

Install:

```text
esp32 by Espressif Systems
```

Recommended:

```text
v3.1.x
```

### 2. Select Your Board

AI-Thinker:

```cpp
#define BOARD_AI_THINKER
```

XIAO ESP32-S3 Sense:

```cpp
#define BOARD_XIAO_ESP32S3_SENSE
```

### 3. Configure Wi-Fi

```cpp
const char* WIFI_SSID     = "YOUR_SSID";
const char* WIFI_PASSWORD = "YOUR_PASSWORD";
```

After initial setup, Wi-Fi settings can be updated through the web interface.

### 4. Recommended Settings

| Setting | Value |
|----------|--------|
| PSRAM | Enabled |
| Partition Scheme | Huge APP |
| CPU Frequency | 240 MHz |

### 5. Upload & Boot

Open Serial Monitor:

```text
115200 baud
```

Successful startup will display:

```text
[SD] Mounted
[CAM] Initialisation successful
[WIFI] Connected
[NTP] Synced
```

---

## Web Interface

Open:

```text
http://DEVICE_IP/
```

Features:

- Live camera preview
- Snapshot access
- Snapshot trigger
- SD safe eject
- SD remount
- Wi-Fi configuration
- Camera orientation controls
- Device status information

---

## Endpoints

| Endpoint | Function |
|-----------|-----------|
| `/` | Web UI |
| `/jpg` | Current JPEG snapshot |
| `/trigger` | Queue immediate snapshot |
| `/status` | JSON telemetry |
| `/reboots` | Reboot history |
| `/wifi` | Get/update Wi-Fi configuration |
| `/orientation` | Get/update camera orientation |
| `/eject` | Safe SD eject |
| `/remount` | SD remount |
| `:81/` | MJPEG stream |

---

## Storage Layout

```text
/
├── bipod-state.txt
├── reboot-history.log
├── 2026-12-05/
│   ├── image.jpg
│   └── image.capture.xmp
└── unsynced/
    └── boot_12345/
```

When time is valid, images are stored in date folders.

When time is unavailable, images are stored in boot-specific folders until synchronization is restored.

---

## Design Philosophy

BIPOD-CAM is built around a simple principle:

> A camera's primary job is to continue collecting images when everything else goes wrong.

The firmware prioritizes:

- Reliability over features
- Capture over connectivity
- Recovery over perfection
- Practical deployment over benchmarks

---

## Known Limitations

- Experimental firmware
- FAT32 SD cards only
- No OTA updates
- HTTPS not currently implemented
- Web interface authentication not yet implemented
- Tamper-response system remains experimental
- Long-term field testing is ongoing

---

## Acknowledgements

Originally derived from Anatoli Arkhipenko's excellent:

https://github.com/Arkhipenko/esp32-cam-mjpeg-multiclient

Extended with:

- Timelapse recording
- SD persistence
- Web management
- Storage maintenance
- Tamper response
- Forensic metadata
- Long-term unattended operation support

---

## License

BIPOD-CAM additions are released under:

- Apache License 2.0

Includes components derived from:

- esp32-cam-mjpeg-multiclient (BSD 3-Clause)

See the repository license files for details.

---

## Disclaimer

BIPOD-CAM is an experimental open-source project intended for lawful and responsible use.

Users are responsible for complying with all applicable privacy, surveillance, recording and data-retention laws within their jurisdiction.

This software is provided **AS IS**, without warranty of any kind.

Respect privacy. Record responsibly.
