# BIPOD-CAM

![bipod-cam](https://github.com/user-attachments/assets/eb52990d-6c26-4d07-9b8a-bf34c2a8066f)

> ⚠️ **EXPERIMENTAL / IN DEVELOPMENT**
>
> BIPOD-CAM is an active firmware prototype. Expect rough edges, breaking changes and occasional hardware quirks while FreeRTOS scheduling, PSRAM buffering, SD-card reliability and long-term stability continue to be refined.
>
> This software is provided without warranty. Use at your own risk.
>
> SD-card removal is supported through the web-based safe-eject procedure. Physical hot-swapping without first ejecting the card is not recommended.

---

## Overview

**BIPOD-CAM** is a lightweight ESP32 camera firmware designed for unattended image capture, network streaming and integration with edge-AI systems.

It provides:

- Multi-client MJPEG streaming.
- Scheduled SD-card timelapse capture.
- On-demand snapshot triggering.
- Persistent timekeeping across reboots.
- Web-based Wi-Fi configuration.
- Primary and secondary Wi-Fi profiles.
- Safe SD-card eject and remount.
- Automatic SD-card removal detection and recovery.
- Automatic storage management.
- Tamper-response functionality.
- JSON telemetry and system diagnostics.
- FreeRTOS task-based camera, streaming and storage operations.
- Watchdog monitoring and scheduled maintenance reboots.

Supported hardware:

- AI-Thinker ESP32-CAM (OV2640 / OV5640).
- Seeed XIAO ESP32-S3 Sense.

BIPOD-CAM forms part of the wider **AI BIPOD** ecosystem, providing live streams and saved images for:

- **bipod-video** — video event extraction.
- **bipod-live** — supervised multi-camera recording.
- **bipod-image** — image classification and sorting.

### Upstream project

Derived from and substantially extended from upon Anatoli Arkhipenko's FreeRTOS-based multi-client MJPEG server:

https://github.com/Arkhipenko/esp32-cam-mjpeg-multiclient

Extended with scheduled timelapse capture, SD persistence, web configuration, tamper response, storage maintenance and improved unattended operation.

---

## Features

### Camera and streaming

- **Multi-client MJPEG:** supports up to six simultaneous clients, including VLC, browsers, Bipod Live and compatible NVR software.
- **Independent client transmission:** each client maintains its own transmission state, preventing a slow viewer from directly stalling other clients.
- **Chunked streaming:** JPEG data is transmitted in 1024-byte chunks.
- **Stalled-client handling:** clients that make no transmission progress for 15 seconds are disconnected.
- **JPEG validation:** checks JPEG start/end markers and configured size limits before publishing frames.
- **PSRAM buffering:** shared camera frames and SD snapshot buffers are allocated in PSRAM.
- **Latest-frame capture:** camera capture uses the latest available frame rather than accumulating an unnecessary backlog.

### Timelapse and snapshots

- Scheduled JPEG capture at a configurable interval.
- On-demand snapshot triggering through `/trigger`.
- Separate SD writer task to keep filesystem operations away from the camera capture path.
- Temporary-file writes followed by rename to the final filename.
- Orphan `.tmp` file cleanup during SD initialization.
- Date-based folders when a valid clock is available.
- Boot-specific folders when time is unavailable.

### Persistent timekeeping

BIPOD-CAM maintains a persistent state file on the SD card.

It records:

- Last known epoch.
- Last known synchronisation epoch.
- Number of reboots since synchronisation.
- Total boot count.
- Previous boot reason.
- Last-used image folder.

On startup, the firmware can seed the system clock from the saved timestamp before attempting NTP synchronisation.

This allows useful timestamps and date-based storage to continue through temporary network outages and power cycles.

### Wi-Fi management

Wi-Fi configuration is stored in ESP32 NVS.

The firmware supports:

- Primary Wi-Fi profile.
- Secondary fallback profile.
- Primary-first connection attempts.
- Automatic profile alternation during reconnection attempts.
- Compile-time credentials as an initial fallback when no NVS profiles exist.
- Web-based configuration without reflashing firmware.
- Optional static IP configuration.
- Configurable WPA3/PMF security requirements.

Wi-Fi passwords are never returned by the configuration GET endpoint. The interface displays whether a password is configured, rather than revealing its contents.

### SD-card management

- Automatic mounting during startup.
- Safe eject through the web interface.
- Manual remount through the web interface.
- Periodic card-presence monitoring.
- Automatic remount attempts when a card is unavailable.
- Cached storage-capacity information.
- Automatic ring-buffer cleanup.
- Protection of the active recording folder.
- Recovery cleanup of orphan temporary files.

**Safe removal procedure:** use the web interface's Safe Eject button, wait for confirmation, and only then remove the card.

### Tamper response

An experimental dead-man's-switch mechanism is included.

The firmware tracks the last successful Wi-Fi connection time in NVS. If the device remains offline beyond the configured threshold and subsequently experiences a qualifying clean power cycle, it can erase its stored Wi-Fi credentials and enter stolen mode.

In stolen mode:

- Wi-Fi is disabled.
- HTTP and MJPEG services are disabled.
- Camera capture continues.
- SD-card timelapse recording continues.
- A warning is printed to Serial.
- The device cannot exit stolen mode through the normal web interface.

**Important:** the current default is `DRY_RUN_WIPE = 1`. This logs the proposed response without actually erasing credentials. The tamper response must be deliberately configured and tested before being relied upon.

This feature is experimental and is not a substitute for physical security or encrypted storage.

---

## HTTP Endpoints

The firmware uses two network ports.

| Port | Server | Purpose |
|---|---|---|
| 80 | `WebServer` | HTTP interface, snapshots, telemetry and configuration |
| 81 | `WiFiServer` | MJPEG multipart stream |

### Endpoint reference

| URL | Method | Function |
|---|---|---|
| `http://IP/` | GET | Web interface with embedded live stream |
| `http://IP/jpg` | GET | Current JPEG snapshot |
| `http://IP/trigger` | GET | Queue an immediate SD snapshot |
| `http://IP/status` | GET | JSON telemetry |
| `http://IP/eject` | GET | Safely unmount SD card |
| `http://IP/remount` | GET | Attempt SD-card remount |
| `http://IP/wifi` | GET | Read Wi-Fi configuration status |
| `http://IP/wifi` | POST | Update Wi-Fi profiles and reboot |
| `http://IP:81/` | GET | Raw MJPEG multipart stream |

### Web interface

Opening the device's root URL provides:

- Embedded live camera stream.
- Links to snapshot, trigger and status endpoints.
- SD-card Safe Eject control.
- SD-card Remount control.
- Primary Wi-Fi SSID configuration.
- Secondary Wi-Fi SSID configuration.
- Password replacement fields.
- Save-and-reboot functionality.

Existing passwords are not displayed. Leaving a password field blank preserves the existing password.

Changing Wi-Fi configuration causes the device to save its new profiles and reboot.

### Wi-Fi configuration API

`GET /wifi` returns SSIDs and password-set indicators.

Example:

```json
{
  "primary": {
    "ssid": "MyNetwork",
    "password_set": true
  },
  "secondary": {
    "ssid": "BackupNetwork",
    "password_set": true
  }
}
```

`POST /wifi` accepts form fields:

- `ssid1`
- `pass1`
- `ssid2`
- `pass2`

An empty password preserves the existing password. An empty SSID represents an unconfigured profile.

---

## `/status` JSON telemetry

The status endpoint provides information for monitoring, diagnostics and integration with external systems.

Example:

```json
{
  "board": "AI_THINKER_ESP32_CAM",
  "hostname": "esp32cam-ABCD",
  "ip": "192.168.30.101",
  "stream_port": 81,
  "uptime_sec": 3600,
  "rssi_dbm": -58,
  "ntp_synced": true,
  "local_time": "2026-12-05T15:45:23",
  "current_epoch": 1764899123,
  "time_source": "ntp",
  "last_known_epoch": 1764899100,
  "sync_epoch": 1764892800,
  "reboots_since_sync": 0,
  "total_boots": 42,
  "prev_boot_reason": "power_on",
  "frame_counter": 108000,
  "active_clients": 2,
  "max_clients": 6,
  "sd_ready": true,
  "sd_total_mb": 122103,
  "sd_free_mb": 119834,
  "saved_snapshots": 180,
  "free_psram_kb": 4218,
  "last_wifi_ok_epoch": 1764899000,
  "offline_threshold_hours": 72,
  "stolen_mode": false,
  "wifi_primary_ssid": "MyNetwork",
  "wifi_primary_password_set": true,
  "wifi_secondary_ssid": "BackupNetwork",
  "wifi_secondary_password_set": true
}
```

Values are illustrative.

### Time source

| Value | Meaning |
|---|---|
| `ntp` | NTP synchronisation has occurred during this boot |
| `estimate` | Time was recovered from persistent SD state |
| `unset` | No valid time source is available |

### Reset reason diagnostics

The firmware identifies ESP-IDF reset reasons, including:

- `power_on`
- `external_pin`
- `software_restart`
- `panic_crash`
- `interrupt_wdt`
- `task_wdt`
- `other_wdt`
- `deep_sleep_wake`
- `brownout`
- `sdio`
- `unrecognized`

The previous self-recorded reboot reason is also stored in the SD state file.

This helps distinguish unexpected power failures, brownouts, watchdog resets and intentional firmware restarts.

---

## Quick Setup — Arduino IDE

### 1. Install the ESP32 board package

Open:

**File → Preferences**

Add the Espressif package URL:

```text
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

Then:

**Tools → Board → Boards Manager**

Search for:

```text
esp32
```

Install:

```text
esp32 by Espressif Systems
```

Recommended:

```text
v3.1.3
```

The firmware uses ESP32 Arduino 3.x APIs. The tested compatibility range should be confirmed against the specific board and core version before deployment.

### 2. Select your board

**AI-Thinker ESP32-CAM**

```text
Tools → Board → ESP32 Arduino → AI Thinker ESP32-CAM
```

**Seeed XIAO ESP32-S3 Sense**

```text
Tools → Board → ESP32 Arduino → XIAO_ESP32S3
```

### 3. Critical board settings

| Setting | AI-Thinker | XIAO Sense |
|---|---|---|
| Partition Scheme | Huge APP | Huge APP |
| PSRAM | Enabled | OPI PSRAM |
| CPU Frequency | 240 MHz | 240 MHz |
| Flash Size | 4 MB | 8 MB |
| Upload Speed | 115200 | 921600 |

PSRAM is required for the camera frame buffers and large JPEG buffers.

Without correctly configured PSRAM, camera initialisation may fail with error `0x105`.

The Huge APP partition provides sufficient application space for the firmware but does not provide an OTA partition.

### 4. Configure Wi-Fi and board selection

At the top of the sketch, select the appropriate board:

```cpp
#define BOARD_AI_THINKER

// Alternatively:
// #define BOARD_XIAO_ESP32S3_SENSE
```

Configure initial Wi-Fi credentials:

```cpp
const char* WIFI_SSID       = "YOUR_SSID";
const char* WIFI_PASSWORD   = "YOUR_PASSWORD";
const char* DEVICE_HOSTNAME = "";
```

Use your own credentials. Do not commit real Wi-Fi passwords to a public repository.

After initial connection, Wi-Fi profiles can be managed through the web interface and stored in NVS.

### 5. Configuration options

The following compile-time settings are defined in the current sketch.

| Setting | Default | Purpose |
|---|---|---|
| `CAM_FRAMESIZE` | `FRAMESIZE_UXGA` | Camera resolution |
| `CAM_JPEG_QUALITY` | `12` | JPEG quality; lower values produce higher quality |
| `FALLBACK_INTERVAL_S` | `20` | Timelapse interval in seconds |
| `MAX_CLIENTS` | `6` | Maximum MJPEG clients |
| `MIN_FREE_SPACE_MB` | `250` | SD cleanup trigger threshold |
| `WDT_TIMEOUT_S` | `30` | Watchdog timeout |
| `REBOOT_INTERVAL_MS` | 14 days | Scheduled maintenance reboot |
| `NTP_REFRESH_INTERVAL_MS` | 1 hour | Defined NTP refresh interval; periodic refresh scheduling is not yet implemented |
| `OFFLINE_WIPE_THRESHOLD_S` | 3 days | Tamper-response offline threshold |
| `DRY_RUN_WIPE` | `1` | Log tamper response without wiping credentials |
| `FORCE_WPA3_PMF` | `true` | Require WPA3/PMF security |

For example, to use HD resolution:

```cpp
#define CAM_FRAMESIZE FRAMESIZE_HD
```

To use a 60-second timelapse interval:

```cpp
#define FALLBACK_INTERVAL_S 60
```

The current camera default is UXGA. Lower resolutions can reduce PSRAM pressure and improve reliability when multiple stream clients are connected.

### 6. Upload — AI-Thinker

The AI-Thinker board requires a USB-to-serial adapter such as an FTDI programmer.

```text
FTDI GND  ── AI Thinker GND
FTDI VCC  ── AI Thinker 5V
FTDI TX   ── AI Thinker RX (U0R)
FTDI RX   ── AI Thinker TX (U0T)
```

Upload procedure:

1. Connect GPIO0 to GND.
2. Tap RESET.
3. Select the board and serial port.
4. Upload the sketch.
5. Release GPIO0 from GND.
6. Tap RESET again to boot the firmware.

Use a stable 5 V supply capable of providing sufficient current for camera, Wi-Fi and SD-card operation.

### 7. Upload — XIAO ESP32-S3 Sense

Connect the board over USB.

Select the XIAO ESP32-S3 board and the appropriate serial port, then upload normally.

Enable USB CDC On Boot if required for Serial Monitor output.

### 8. Verify startup

Open Serial Monitor at:

```text
115200 baud
```

A successful startup should show diagnostic output similar to:

```text
=== Bipod ESP32 Camera ===
[SD] Mounted. Total: ... MB, Free: ... MB
[STATE] prev: last_epoch=... sync_epoch=...
[MEM] PSRAM detected: YES
[MEM] PSRAM free: ... KB
[CAM] Initialisation successful
[BOOT] Reset reason: ...
[SYS] Hostname: esp32cam-ABCD
[WIFI] Connected! IP: ...
[NTP] Synced! Local time: ...
```

The exact order and messages depend on hardware, network availability and SD-card state.

---

## SD-card setup

BIPOD-CAM uses FAT32.

Cards formatted as exFAT may not mount using the current SD filesystem configuration.

A 64 KB cluster size is recommended for larger cards.

### Linux

Identify the correct device before formatting:

```bash
sudo umount /dev/sdX1 2>/dev/null
sudo mkfs.fat -F 32 -s 64 /dev/sdX1
```

### Windows

Use a FAT32 formatting utility such as Rufus or fat32format for cards larger than the Windows built-in formatter's usual 32 GB limit.

### macOS

Use Disk Utility or an appropriate FAT32 formatting utility.

Always verify the selected device before formatting. Formatting destroys existing data.

### Board-specific SD connections

**AI-Thinker ESP32-CAM**

Uses the onboard microSD slot through SD_MMC in 1-bit mode:

```cpp
SD_MMC.begin("/sdcard", true);
```

The 1-bit configuration reduces pin contention with other onboard functions.

**XIAO ESP32-S3 Sense**

Uses the expansion board's microSD slot through SPI.

| Signal | GPIO |
|---|---:|
| SCK | 7 |
| MISO | 8 |
| MOSI | 9 |
| CS | 21 |

The firmware initialises SPI using:

```cpp
SPI.begin(7, 8, 9, 21);
SD.begin(21, SPI, 40000000);
```

The argument order matters.

### SD folder layout

Example:

```text
/
├── bipod-state.txt
├── 2026-12-05/
│   ├── 15-45-23_0001.jpg
│   └── 15-45-43_2345.jpg
└── unsynced/
    └── boot_12345/
        ├── img_000001.jpg
        └── img_000002.jpg
```

When a valid clock is available, images are saved into date-based folders.

When no valid time is available, images are stored under a boot-specific folder in `/unsynced/`.

### Automatic storage management

The ring buffer uses:

```cpp
#define MIN_FREE_SPACE_MB 250
```

When free space falls below the configured threshold, the firmware attempts to reclaim storage.

The cleanup target is four times the threshold.

The firmware:

- Identifies candidate folders.
- Excludes protected folders and the active recording folder.
- Sorts candidates alphabetically.
- Removes candidate folders until sufficient free space is available or the cleanup safety limit is reached.

Date-formatted folder names sort chronologically. Boot-folder names are identifiers rather than guaranteed chronological timestamps.

---

## Persistent timekeeping and NTP

The firmware stores its time state in:

```text
/bipod-state.txt
```

Example:

```text
last_epoch=1764899100
last_iso=2026-12-05T15:45:00
sync_epoch=1764892800
reboots_since_sync=3
total_boots=42
last_boot_reason=power_on
last_folder=/2026-12-05
```

### Startup sequence

When a valid state file exists:

1. The firmware reads the previous state.
2. It increments the reboot counters.
3. It estimates the current time using the previous epoch and reboot overhead.
4. It seeds the system clock.
5. It attempts NTP synchronisation when Wi-Fi is connected.

On successful NTP synchronisation, the firmware updates the persistent state and resets the reboot-since-sync counter.

### NTP configuration

The current configuration uses:

```cpp
const char* NTP_PRIMARY   = "192.168.30.1";
const char* NTP_SECONDARY = "nz.pool.ntp.org";
const char* TZ_INFO       = "NZST-12NZDT-13,M9.5.0/2,M4.1.0/3";
```

Change the primary server to suit your network.

The timezone configuration is for New Zealand, including daylight saving transitions.

The boot synchronisation routine waits for up to eight 500 ms polling intervals.

**Development note:** periodic NTP refresh and background retry scheduling are intended features, but the current main loop does not yet implement the complete retry/refresh schedule. Do not assume that `NTP_REFRESH_INTERVAL_MS` currently causes hourly synchronisation.

Persistent time recovery is useful for maintaining sensible image folder names during outages, but estimated timestamps are not forensic-grade time records.

---

## FreeRTOS architecture

The firmware separates camera capture, network transmission and SD operations into dedicated tasks.

| Task | Responsibility |
|---|---|
| `cameraCaptureTask` | Camera acquisition, JPEG validation, frame publication and snapshot queueing |
| `streamPushTask` | Multi-client MJPEG transmission |
| `sdWriterTask` | Writes queued JPEG snapshots to SD |
| `sdMonitorTask` | Detects card removal and attempts remounting |

### Camera capture

The camera task:

- Retrieves camera frames.
- Validates JPEG data.
- Publishes the latest frame to the shared stream buffer.
- Queues timelapse images when the capture interval expires.
- Returns camera frame buffers promptly.
- Reboots after repeated consecutive camera capture failures.

### Streaming

The stream task:

- Accepts up to six clients.
- Maintains independent transmission offsets for each client.
- Sends JPEG data in bounded chunks.
- Drops clients that remain stalled beyond the configured timeout.

### SD writer

The SD writer handles queued snapshots separately from camera capture.

This reduces the likelihood that slow filesystem operations will directly interfere with camera frame acquisition.

### Watchdog

The configured watchdog timeout is 30 seconds.

The main loop, camera capture task, SD writer task and SD monitor task participate in watchdog monitoring.

The stream task is not currently registered as a watchdog-monitored task.

---

## Tamper-response configuration

The current settings are:

```cpp
#define OFFLINE_WIPE_THRESHOLD_S (3UL * 24UL * 3600UL)
#define DRY_RUN_WIPE 1
```

The mechanism checks:

- Whether a previous successful Wi-Fi connection time exists.
- Whether the offline period exceeds the configured threshold.
- Whether the current reset reason represents a qualifying clean power cycle.
- Whether the device was previously marked as tampered.

With dry-run enabled, the firmware logs what it would have done but does not erase credentials.

For a real credential-wipe test, use a controlled test device and understand that the current stolen-mode state is persistent.

**Security limitations:**

- Wi-Fi passwords are stored in plaintext in NVS.
- Physical access to the device may allow extraction of stored credentials.
- The current mechanism does not protect against all physical tampering or deliberate power manipulation.
- Stolen mode is not reversible through the normal web interface.
- This mechanism is experimental and must not be treated as a guaranteed anti-theft system.

---

## Known limitations

- **Experimental firmware:** long-duration reliability and recovery behaviour remain under development.
- **SD removal:** use Safe Eject before physical removal. Unexpected removal is detected and recovery is attempted, but data loss is possible.
- **Power supply:** brownouts can cause unexpected resets and filesystem corruption. Use a stable supply.
- **PSRAM pressure:** high camera resolutions, multiple clients and simultaneous SD activity can compete for available memory and bandwidth.
- **JPEG size limits:** frames exceeding configured JPEG safety limits are rejected.
- **Snapshot availability:** `/jpg` returns HTTP 503 when no usable frame is available or a snapshot copy cannot be allocated.
- **FAT32 only:** exFAT is not supported by the current filesystem setup.
- **No OTA:** firmware updates require serial re-flashing.
- **NTP:** persistent time recovery works independently of NTP, but estimated time can drift.
- **Tamper response:** currently defaults to dry-run mode and is not a substitute for physical security.
- **Wi-Fi security:** WPA3/PMF enforcement may need to be disabled for networks that do not support the configured security requirements.

---

## Future reliability improvements

The following are development goals rather than claims of completed functionality.

### Memory and PSRAM

- Log the largest available PSRAM block periodically.
- Compare largest-block size against total free PSRAM.
- Investigate fixed-size JPEG buffers.
- Verify that long-term PSRAM fragmentation remains controlled.

### Diagnostics

- Complete periodic NTP retry and refresh scheduling.
- Track camera capture failures in telemetry.
- Track SD remount counts.
- Track Wi-Fi reconnect counts.
- Expand runtime health diagnostics.

### Long-term testing

- Verify 30+ day uptime.
- Test SD recovery following unexpected removal.
- Test power outage recovery.
- Test NTP recovery after extended network outages.
- Test multiple simultaneous MJPEG clients under sustained load.
- Test tamper-response behaviour using controlled hardware.

---

## Related AI BIPOD projects

| Project | Purpose |
|---|---|
| **bipod-video** | Video event extraction |
| **bipod-live** | Supervised multi-camera event recording with pre-event buffers and SQLite archive |
| **bipod-image** | Image classification and sorting |
| **bipod-rknn** | Rockchip RKNN NPU inference and image/video processing |
| **bipod-ov** | OpenVINO-powered image processing |

BIPOD-CAM supplies live MJPEG streams and saved SD-card images to the wider AI BIPOD ecosystem.

---

## License

### BIPOD-CAM additions

Licensed under the Apache License 2.0.

See:

- `LICENSE`

### Upstream MJPEG multi-client server

Based on **esp32-cam-mjpeg-multiclient** by Anatoli Arkhipenko.

Licensed under the BSD 3-Clause License.

See:

- `LICENSE-BSD-3-Clause`

---

## Acknowledgements

BIPOD-CAM would not exist without the efforts of many individuals and communities within the open-source ecosystem.

Special thanks to:

- **Anatoli Arkhipenko** for the original FreeRTOS-based multi-client ESP32-CAM streaming architecture.
- **Espressif Systems** for the ESP32 platform, camera drivers, Arduino support and FreeRTOS integration.
- The wider **ESP32**, **Arduino**, **FreeRTOS** and **Open Source** communities.

Additional thanks to the AI assistants that helped accelerate development, experimentation, documentation and code review:

- Microsoft Copilot
- ChatGPT
- DeepSeek

---

## Disclaimer

BIPOD-CAM is experimental camera firmware intended for lawful, ethical and responsible use.

Users are solely responsible for complying with all applicable laws, regulations, privacy requirements and consent obligations within their jurisdiction. This includes laws relating to video recording, surveillance, workplace monitoring, public-space monitoring, data retention, wireless networking and the collection or storage of images.

The authors and contributors make no guarantees regarding fitness for any particular purpose, reliability, accuracy, security, regulatory compliance or suitability for production, commercial or safety-critical environments.

This software is provided **"AS IS"**, without warranty of any kind, express or implied.

BIPOD-CAM is not intended for use in life-safety systems, security systems where failure could result in injury or loss, law-enforcement activities, military applications, or any environment where malfunction could pose a risk to people, property, animals or critical infrastructure.

By using this software, you acknowledge that you assume all risks associated with its installation, configuration, deployment and operation.

**If you deploy cameras, respect people's privacy. Record responsibly, comply with local laws and obtain consent where required.**

---

*BIPOD-CAM is an independent open-source project created for experimentation, learning, home automation, edge-AI research and maker applications. It is not affiliated with or endorsed by Espressif Systems, Microsoft, OpenAI, DeepSeek, Rockchip, Intel or any other third-party organisation referenced within this repository.*
