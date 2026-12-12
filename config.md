# BIPOD-CAM Configuration & Installation Guide

This guide covers installation, board configuration, SD card preparation, Wi-Fi setup and recommended deployment settings for BIPOD-CAM.

---

> Looking for a project overview, features and architecture?
>
> Return to [README.md](../README.md)

# Table of Contents

- [Supported Hardware](#supported-hardware)
- [Arduino IDE Setup](#arduino-ide-setup)
  - [Install ESP32 Support](#install-esp32-support)
- [Board Configuration](#board-configuration)
  - [AI-Thinker ESP32-CAM](#ai-thinker-esp32-cam)
  - [XIAO ESP32-S3 Sense](#xiao-esp32-s3-sense)
- [Select Target Board](#select-target-board)
- [Initial Wi-Fi Configuration](#initial-wi-fi-configuration)
- [Important Configuration Options](#important-configuration-options)
- [Recommended Defaults](#recommended-defaults)
- [Optional Static IP Configuration](#optional-static-ip-configuration)
- [Camera Configuration](#camera-configuration)
  - [Resolution](#resolution)
  - [JPEG Quality](#jpeg-quality)
- [Timelapse Configuration](#timelapse-configuration)
- [MJPEG Streaming Configuration](#mjpeg-streaming-configuration)
- [Storage Configuration](#storage-configuration)
  - [Minimum Free Space](#minimum-free-space)
- [SD Card Preparation](#sd-card-preparation)
- [AI-Thinker Upload Procedure](#ai-thinker-upload-procedure)
- [XIAO ESP32-S3 Upload Procedure](#xiao-esp32-s3-upload-procedure)
- [First Startup](#first-startup)
- [Accessing the Camera](#accessing-the-camera)
- [Camera Orientation](#camera-orientation)
- [Audio Event Capture](#audio-event-capture-xiao-esp32-s3-sense)
- [Audio Trigger Configuration](#audio-trigger-configuration)
- [Time Synchronization](#time-synchronization)
- [Tamper Response](#tamper-response)
- [Recommended Deployments](#recommended-deployments)
  - [Farm Gate](#farm-gate)
  - [Wildlife Camera](#wildlife-camera)
  - [Workshop Camera](#workshop-camera)
- [Deployment Checklist](#deployment-checklist)
- [Troubleshooting](#troubleshooting)
- [Known Limitations](#known-limitations)

# Supported Hardware

BIPOD-CAM currently supports:

| Board | Supported |
|---------|---------|
| AI-Thinker ESP32-CAM | ✅ |
| Seeed XIAO ESP32-S3 Sense | ✅ |

Recommended:

- AI-Thinker ESP32-CAM for low-cost camera deployments.
- XIAO ESP32-S3 Sense for audio-triggered image capture and improved processing capability.

---

# Arduino IDE Setup

## Install ESP32 Support

Open:

```text
File → Preferences
```

Add:

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

Then open:

```text
Tools → Board → Boards Manager
```

Search for:

```text
esp32
```

Install:

```text
esp32 by Espressif Systems
```

Recommended version:

```text
3.1.x
```

---

# Board Configuration

## AI-Thinker ESP32-CAM

Select:

```text
Tools → Board → AI Thinker ESP32-CAM
```

Recommended settings:

| Setting | Value |
|----------|----------|
| CPU Frequency | 240 MHz |
| Flash Frequency | 80 MHz |
| Flash Mode | QIO |
| Partition Scheme | Huge APP |
| PSRAM | Enabled |
| Upload Speed | 115200 |

---

## XIAO ESP32-S3 Sense

Select:

```text
Tools → Board → XIAO_ESP32S3
```

Recommended settings:

| Setting | Value |
|----------|----------|
| CPU Frequency | 240 MHz |
| USB CDC On Boot | Enabled |
| Flash Size | 8MB |
| Partition Scheme | Huge APP |
| PSRAM | OPI PSRAM |
| Upload Speed | 921600 |

---

# Select Target Board

At the top of the sketch:

### AI-Thinker

```cpp
#define BOARD_AI_THINKER
// #define BOARD_XIAO_ESP32S3_SENSE
```

### XIAO ESP32-S3 Sense

```cpp
// #define BOARD_AI_THINKER
#define BOARD_XIAO_ESP32S3_SENSE
```

Only one board definition should be enabled.

---

# Initial Wi-Fi Configuration

Edit:

```cpp
const char* WIFI_SSID       = "YOUR_SSID";
const char* WIFI_PASSWORD   = "YOUR_PASSWORD";
const char* DEVICE_HOSTNAME = "";
```

Example:

```cpp
const char* WIFI_SSID       = "FarmWiFi";
const char* WIFI_PASSWORD   = "ChangeMe";
const char* DEVICE_HOSTNAME = "gatecam";
```

After the first successful connection, Wi-Fi settings can be updated through the web interface.

---

# Optional Static IP Configuration

By default DHCP is used.

To enable a static address:

```cpp
#define USE_STATIC_IP true
```

Configure:

```cpp
IPAddress STATIC_IP      (192,168,30,101);
IPAddress STATIC_GATEWAY (192,168,30,1);
IPAddress STATIC_SUBNET  (255,255,255,0);
IPAddress STATIC_DNS1    (192,168,30,1);
```

---

# Camera Configuration

## Resolution

Default:

```cpp
#define CAM_FRAMESIZE FRAMESIZE_UXGA
```

Recommended alternatives:

| Resolution | Setting |
|------------|------------|
| UXGA (1600×1200) | FRAMESIZE_UXGA |
| HD (1280×720) | FRAMESIZE_HD |
| SVGA (800×600) | FRAMESIZE_SVGA |
| VGA (640×480) | FRAMESIZE_VGA |

For long-term reliability or multiple stream clients, HD is often a good compromise.

Example:

```cpp
#define CAM_FRAMESIZE FRAMESIZE_HD
```

---

## JPEG Quality

Default:

```cpp
#define CAM_JPEG_QUALITY 12
```

Lower values increase quality and file size.

Typical range:

```cpp
10 - 20
```

---

# Timelapse Configuration

Default:

```cpp
#define FALLBACK_INTERVAL_S 20
```

Examples:

### 30 seconds

```cpp
#define FALLBACK_INTERVAL_S 30
```

### 1 minute

```cpp
#define FALLBACK_INTERVAL_S 60
```

### 5 minutes

```cpp
#define FALLBACK_INTERVAL_S 300
```

---

# MJPEG Streaming Configuration

Default:

```cpp
#define MAX_CLIENTS 6
```

Adjust based on network and memory requirements.

Example:

```cpp
#define MAX_CLIENTS 3
```

for lower resource usage.

---

# Storage Configuration

## Minimum Free Space

Default:

```cpp
#define MIN_FREE_SPACE_MB 250
```

When free space falls below this threshold, the automatic ring buffer begins deleting older recordings.

Examples:

### 64GB Card

```cpp
#define MIN_FREE_SPACE_MB 250
```

### 256GB Card

```cpp
#define MIN_FREE_SPACE_MB 1000
```

---

# SD Card Preparation

BIPOD-CAM expects:

```text
FAT32
```

Recommended:

```text
64KB clusters
```

Recommended card sizes:

| Size | Suitable |
|--------|--------|
| 32GB | ✅ |
| 64GB | ✅ |
| 128GB | ✅ |

Larger FAT32-formatted cards may also function, but have not been extensively tested.

Avoid low-quality or counterfeit cards.

Industrial or High Endurance cards are preferred for continuous deployments.

Examples:

- Samsung Pro Endurance
- SanDisk Max Endurance
- Kingston High Endurance

---

# AI-Thinker Upload Procedure

Required:

- FTDI programmer
- USB-to-Serial adapter

Connections:

```text
FTDI GND → GND
FTDI VCC → 5V
FTDI TX  → U0R
FTDI RX  → U0T
```

Upload:

1. Connect GPIO0 to GND
2. Press RESET
3. Upload firmware
4. Disconnect GPIO0 from GND
5. Press RESET again

---

# XIAO ESP32-S3 Upload Procedure

Connect USB.

Select:

```text
XIAO_ESP32S3
```

Upload normally.

If Serial output does not appear:

```text
Enable USB CDC on Boot
```

and re-upload.

---

# First Startup

Open Serial Monitor:

```text
115200 baud
```

Expected output:

```text
=== Bipod ESP32 Camera ===

[SD] Mounted
[CAM] Initialisation successful
[BOOT] Reset reason: power_on
[WIFI] Connected
[NTP] Synced
```

---

# Accessing The Camera

Open:

```text
http://DEVICE_IP/
```

Example:

```text
http://192.168.30.101/
```

The web interface provides:

- Live camera preview
- Snapshot access
- Snapshot trigger
- Wi-Fi management
- Camera orientation controls
- SD safe eject
- SD remount
- Device status information

---

# Camera Orientation

The web interface supports:

- Horizontal mirror
- Vertical flip

Settings are stored in ESP32 NVS and persist across reboots.

No firmware reflash is required.

---

# Audio Event Capture (XIAO ESP32-S3 Sense)

BIPOD-CAM continuously monitors microphone levels using RMS analysis.

When sound exceeds the configured threshold:

1. The event is detected.
2. The most recent camera frame is copied.
3. A snapshot is queued.
4. The image is written to SD card.

Protection mechanisms include:

- Trigger cooldown period
- Daily trigger limits
- Background audio sampling

This allows image capture during:

- Vehicle arrivals
- Gates opening
- Wildlife movement
- Workshop activity
- Unexpected impacts or disturbances

The microphone is used as an event detector rather than as the primary evidence source.

---

# Time Synchronization

Default configuration:

```cpp
const char* NTP_PRIMARY   = "192.168.30.1";
const char* NTP_SECONDARY = "nz.pool.ntp.org";
```

Default timezone:

```cpp
NZST-12NZDT-13,M9.5.0/2,M4.1.0/3
```

Change these values to match your region.

When NTP is unavailable, BIPOD-CAM uses persistent state from previous operation to maintain sensible timestamps.

---

# Tamper Response

Default settings:

```cpp
#define OFFLINE_WIPE_THRESHOLD_S (3UL * 24UL * 3600UL)
#define DRY_RUN_WIPE 1
```

Current default behavior:

- Monitor extended offline periods
- Log potential tamper events
- Do not erase credentials

To enable live credential erasure:

```cpp
#define DRY_RUN_WIPE 0
```

Test carefully before deployment.

---

# Recommended Deployments

## Farm Gate

```text
Board: XIAO ESP32-S3 Sense
Storage: 128GB
Timelapse: 30 seconds
Audio Trigger: Enabled
```

## Wildlife Camera

```text
Board: AI Thinker ESP32-CAM
Storage: 128GB
Timelapse: 60 seconds
Audio Trigger: N/A
```

## Workshop Camera

```text
Board: XIAO ESP32-S3 Sense
Storage: 64GB
Timelapse: 20 seconds
Audio Trigger: Enabled
```

## Deployment Checklist

Before field deployment:

- PSRAM enabled
- Camera functioning correctly
- SD card tested
- Timelapse captures verified
- Time synchronization verified
- Wi-Fi reconnect tested
- Safe eject tested
- Power supply validated
- Tamper settings reviewed

Recommended burn-in period:

- 24–48 hours continuous operation

---

# Troubleshooting

## Camera Init Failed

Check:

- Correct board selected
- PSRAM enabled
- Camera cable seated correctly
- Stable power supply

## SD Mount Failed

Check:

- FAT32 formatting
- SD card seated correctly
- Supported card size
- Card health

## Repeated Brownouts

Check:

- Power supply quality
- USB cable quality
- Current capability

ESP32 camera modules are sensitive to voltage drops during Wi-Fi transmission.

## Wi-Fi Won't Connect

Check:

- SSID and password
- WPA2/WPA3 compatibility
- Signal strength
- Static IP configuration

---

# Known Limitations

- Experimental firmware
- No OTA updates
- HTTPS not implemented
- HTTP authentication not implemented
- FAT32 only
- Long-term field validation in progress
- Tamper response remains experimental

---

## Additional Documentation

Project overview and architecture:

- ../README.md

Forensics, telemetry and API documentation may be provided in future reference guides.
