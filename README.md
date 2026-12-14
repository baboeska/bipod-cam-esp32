# BIPOD-CAM

![bipod-cam]

> ESP32 camera firmware designed for unattended image collection, monitoring, and edge deployments.

BIPOD-CAM records images to SD card, streams MJPEG to multiple clients, survives network outages, maintains time awareness across reboots, and continues operating without cloud services.
Currently experimental software.

Supported hardware:

- ✅ AI-Thinker ESP32-CAM
- ✅ Seeed XIAO ESP32-S3 Sense

Typical use cases include:

- Wildlife monitoring
- Farm gates
- Driveways
- Workshops
- Remote properties
- Research projects
- Edge-AI dataset collection

---

# Why BIPOD-CAM?

Many ESP32 camera projects focus primarily on live viewing.

BIPOD-CAM focuses on unattended operation and long-term image collection.

If Wi-Fi fails, image capture continues.

If NTP becomes unavailable, chronological continuity is preserved where possible.

If power is interrupted, state information is recovered on reboot.

If storage fills, the ring buffer can automatically recover space.

No cloud services.

No subscriptions.

No vendor lock-in.

Just a camera that keeps collecting images.

---

# Key Features

## Capture & Streaming

- Multi-client MJPEG streaming
- Browser-compatible live view
- VLC-compatible live view
- Snapshot endpoint
- Manual image trigger
- JPEG integrity validation
- Timelapse image capture
- Source-tagged image naming

## Event Detection

### Visual Activity Detection

BIPOD-CAM can monitor the camera image for significant scene changes and automatically capture images when activity is detected.

Features:

- Grayscale scene comparison
- Configurable sensitivity
- Configurable scan interval
- Trigger cooldown protection
- Daily event limits
- Automatic event image capture

Example:

```text
V_20-00-36_0613.jpg
```

### Audio Event Capture (XIAO ESP32-S3 Sense)

When deployed on the Seeed XIAO ESP32-S3 Sense, BIPOD-CAM can use the onboard microphone to monitor ambient sound levels.

When sound exceeds a configurable threshold, the current image is captured and saved.

Features:

- Live audio streaming
- RMS-based sound analysis
- Configurable trigger threshold
- Trigger cooldown protection
- Daily event limits
- Automatic image capture

Example:

```text
A_20-15-41_1122.jpg
```

## Reliability

- FreeRTOS task architecture
- Task watchdog supervision
- Automatic recovery mechanisms
- Scheduled maintenance reboot
- SD-card removal detection
- SD-card remount attempts
- Persistent reboot history
- Persistent operational state

## Storage

- Timelapse recording
- Event-driven image capture
- Safe SD-card eject
- Automatic ring-buffer cleanup
- Active capture folder protection
- Source-tagged image storage

## Network Management

- Web-based Wi-Fi configuration
- Primary and secondary Wi-Fi profiles
- WPA3 / PMF support
- Static IP support
- Automatic reconnection handling

## Tamper Response

Experimental capability to:

- Monitor extended offline periods
- Wipe stored Wi-Fi credentials
- Enter reduced-network recording mode
- Continue recording without network services

---

# Image Source Attribution

Captured images are tagged according to their origin.

| Prefix | Source |
|----------|----------|
| T_ | Timelapse capture |
| V_ | Visual activity event |
| A_ | Audio-triggered event |
| M_ | Manual capture (reserved) |

Example:

```text
2026-12-14/
├── T_20-00-47_0841.jpg
├── V_20-00-36_0613.jpg
├── A_20-15-41_1122.jpg
```

This simplifies image review during unattended deployments.

---

# Architecture

```text
                    Camera
                       │
                       ▼
                 BIPOD-CAM
                       │
      ┌────────────────┼────────────────┐
      │                │                │
      ▼                ▼                ▼
 MJPEG Stream     Timelapse       Event Capture
                    Capture             │
                                         ▼
                     ┌───────────────────┴───────────────────┐
                     │                                       │
                     ▼                                       ▼
              Visual Detection                      Audio Detection
                                                     (XIAO S3 Sense)
                     │                                       │
                     └───────────────┬───────────────────────┘
                                     ▼
                              Snapshot Queue
                                     │
                                     ▼
                             Source Tagged Storage

                              T = Timelapse
                              V = Visual Event
                              A = Audio Event
                              M = Manual Trigger


                              BIPOD Ecosystem

                bipod-live   bipod-video   bipod-image
```

---

# Example Deployment

## Farm Gate Camera

Hardware:

- XIAO ESP32-S3 Sense
- microSD card
- Wi-Fi connection
- Timelapse enabled

Operation:

- Captures images continuously.
- Streams MJPEG when connected.
- Records locally when unattended.
- Captures image events based on audio and visual activity.
- Attempts recovery from SD-card interruptions.
- Automatically resumes network services when connectivity returns.

## Wildlife Monitoring

Hardware:

- AI-Thinker ESP32-CAM
- Large-capacity microSD card
- Solar or fixed power source

Operation:

- Periodic timelapse image collection
- Visual activity-triggered captures
- Long-term unattended operation
- Local image retention without cloud dependency

---

# Quick Start

Install:

```text
esp32 by Espressif Systems
```

Select your hardware:

```cpp
#define BOARD_AI_THINKER
```

or

```cpp
#define BOARD_XIAO_ESP32S3_SENSE
```

Configure Wi-Fi credentials or use the web configuration interface.

Enable PSRAM.

Build and upload the firmware.

Open:

```text
http://DEVICE_IP/
```

For detailed configuration and deployment guidance see:

```text
docs/bipod-cam-reference.md
```

---

# HTTP Endpoints

| Endpoint | Purpose |
|----------|----------|
| `/` | Web interface |
| `/jpg` | Snapshot capture |
| `/trigger` | Manual trigger |
| `/status` | JSON status |
| `/reboots` | Reboot history |
| `/wifi` | Wi-Fi management |
| `/orientation` | Camera orientation |
| `/eject` | Safe SD eject |
| `/remount` | SD remount |
| `:81/` | MJPEG stream |

---

# BIPOD Ecosystem

| Project | Purpose |
|----------|----------|
| bipod-image | Image processing and classification |
| bipod-video | Video event extraction |
| bipod-live | Multi-camera monitoring |
| bipod-rknn | Rockchip NPU processing |
| bipod-ov | OpenVINO processing |

BIPOD-CAM provides image acquisition and streaming capabilities for the wider BIPOD ecosystem.

---

# Documentation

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
- Configuration reference
- Telemetry reference
- Wi-Fi management
- Tamper-response behaviour
- Troubleshooting

---

# License

Apache License 2.0

Derived in part from:

https://github.com/Arkhipenko/esp32-cam-mjpeg-multiclient

(BSD 3-Clause)

---

# Disclaimer

BIPOD-CAM is intended for lawful and responsible use.

Users are responsible for complying with all applicable privacy, surveillance, recording, and monitoring laws within their jurisdiction.

Provided AS IS without warranty.
