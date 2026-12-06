# BIPOD-CAM

![bipod-cam](https://github.com/user-attachments/assets/eb52990d-6c26-4d07-9b8a-bf34c2a8066f)

> ⚠️ **EXPERIMENTAL / IN DEVELOPMENT**
>
> BIPOD-CAM is currently an active prototype. Expect rough edges, breaking changes, and occasional hardware quirks while FreeRTOS task scheduling, PSRAM buffering, SD-card timelapse capture, and long-term stability continue to be refined.
>
> This software is provided without warranty. Use at your own risk.
> No SD hotswapping yet.

---

## Overview

**BIPOD-CAM** is a lightweight ESP32 camera firmware providing:

- Multi-client MJPEG streaming
- SD-card timelapse capture
- On-demand snapshots
- Persistent timekeeping across reboots
- JSON telemetry
- Automatic storage management

Designed for inexpensive ESP32 camera boards, BIPOD-CAM can operate as either:

- A standalone timelapse camera
- A network MJPEG camera
- A data source for downstream AI processing

BIPOD-CAM forms part of the wider **AI BIPOD** ecosystem and can feed:

- **bipod-video** (Video event extraction)
- **bipod-live** (Supervised multi-camera recording)
- **bipod-image** (Image classification and sorting)

Built upon Anatoli Arkhipenko's excellent FreeRTOS-based multi-client MJPEG server:

https://github.com/Arkhipenko/esp32-cam-mjpeg-multiclient

and extended with:

- Scheduled timelapse capture
- Triggered snapshots
- SD-card persistence
- Automatic storage maintenance
- JSON telemetry endpoints
- Improved unattended operation

---

## Features

- **Multi-client MJPEG streaming** - up to 6 simultaneous clients (VLC, browsers, `bipod-live`, Frigate). Each client receives frame-skipping independently, ensuring a slow viewer never stalls the stream for others.
- **Timelapse capture** - periodic JPEG writes to microSD without blocking active streaming clients. Atomic writes (`.tmp` → rename) survive power interruptions.
- **Persistent time tracking** - survives reboots and power loss via a state file stored on SD card.
- **On-demand snapshots** - `/trigger` immediately captures an image in addition to the normal schedule.
- **HTTP telemetry** - `/status` returns uptime, RSSI, NTP status, reboot counters, SD usage, free PSRAM, and active client count.
- **SD card ring buffer** - automatically removes oldest folders when storage becomes limited.
- **Watchdog + scheduled reboot** - 30-second hardware watchdog plus a staggered 14-day maintenance reboot.
- **Hardware support**:
  - AI-Thinker ESP32-CAM (OV2640 / OV5640)
  - Seeed XIAO ESP32-S3 Sense

---

## HTTP Endpoints

The firmware exposes **two ports**:

| Port | Server | Purpose |
|--------|--------|--------|
| **80** | `WebServer` | `/`, `/jpg`, `/trigger`, `/status` |
| **81** | `WiFiServer` | Raw MJPEG stream |

| URL | Method | Returns |
|--------|--------|--------|
| `http://<ip>/` | GET | Landing page with embedded live video |
| `http://<ip>/jpg` | GET | Single JPEG snapshot |
| `http://<ip>/trigger` | GET | Queue an immediate SD snapshot |
| `http://<ip>/status` | GET | JSON telemetry |
| `http://<ip>:81/` | GET | MJPEG multipart stream |

---

## `/status` JSON Schema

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
  "prev_boot_reason": "scheduled",
  "frame_counter": 108000,
  "active_clients": 2,
  "max_clients": 6,
  "sd_ready": true,
  "sd_total_mb": 122103,
  "sd_free_mb": 119834,
  "saved_snapshots": 180,
  "free_psram_kb": 4218
}
```

`time_source` can be:

| Value | Meaning |
|---------|---------|
| `"ntp"` | NTP synchronization has occurred since boot |
| `"estimate"` | Time recovered from SD state file but not yet NTP synced |
| `"unset"` | No valid time source available |

---

# Quick Setup (Arduino IDE)

## 1. Install the ESP32 Board Package

Open:

**File → Preferences**

Add:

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

Also compatible:

```text
3.0.x – 3.1.x
```

Avoid:

```text
2.x
```

Missing:

```cpp
esp_task_wdt_reconfigure()
```

And avoid:

```text
3.2+
```

due to camera regressions observed on AI-Thinker boards.

---

## 2. Select Your Board

### AI-Thinker ESP32-CAM

```text
Tools → Board → ESP32 Arduino → AI Thinker ESP32-CAM
```

### Seeed XIAO ESP32-S3 Sense

```text
Tools → Board → ESP32 Arduino → XIAO_ESP32S3
```

---

## 3. Critical Board Settings

| Setting | AI Thinker | XIAO Sense | Why |
|----------|----------|----------|----------|
| Partition Scheme | Huge APP (3MB No OTA / 1MB SPIFFS) | Huge APP | Default app partition is too small |
| PSRAM | Enabled | OPI PSRAM | Required for camera operation |

Without PSRAM:

```cpp
esp_camera_init()
```

typically fails with:

```text
0x105
```

### Other Settings

- **CPU Frequency:** 240 MHz
- **Flash Size:** 4 MB (AI Thinker), 8 MB (XIAO)
- **Upload Speed:** 115200 (AI Thinker), 921600 (XIAO)
- **Core Debug Level:** None

---

## 4. Configure Wi-Fi and Build Flags

Edit:

```cpp
const char* WIFI_SSID       = "YOUR_SSID";
const char* WIFI_PASSWORD   = "YOUR_PASSWORD";
const char* DEVICE_HOSTNAME = "";
```

Board selection:

```cpp
#define BOARD_AI_THINKER

// or

#define BOARD_XIAO_ESP32S3_SENSE
```

Optional build-time overrides (via sketch.json, arduino-cli, or #define at the top of the file):
Flag	Default	Purpose
FALLBACK_INTERVAL_MS	60000	Timelapse interval. Set 20000UL for 20 s.
CAM_FRAMESIZE	FRAMESIZE_SVGA	FRAMESIZE_VGA, FRAMESIZE_SVGA, FRAMESIZE_HD, FRAMESIZE_FHD
CAM_JPEG_QUALITY	12	0–63, lower = better quality / larger files
FORCE_WPA3_PMF	false	Set true only if your AP is WPA3-SAE + PMF-required

For Arduino IDE 2.x, save a sketch.json next to the .ino:
json

{
  "cpu": "esp32",
  "fqbn": "esp32:esp32:esp32cam:PartitionScheme=huge_app,PSRAM=enabled",
  "compile": {
    "extra_flags": "-DBOARD_AI_THINKER -DFALLBACK_INTERVAL_MS=20000UL -DCAM_FRAMESIZE=FRAMESIZE_HD"
  }
}

5. Upload — AI Thinker (no USB chip, needs FTDI)
text

FTDI GND  ── AI Thinker GND
FTDI VCC  ── AI Thinker 5V
FTDI TX   ── AI Thinker RX (U0R)
FTDI RX   ── AI Thinker TX (U0T)

    Jumper GPIO0 → GND (bootloader mode)

    Tap RESET

    Release the GPIO0 jumper

    Sketch → Upload in Arduino IDE

    When done, tap RESET again to boot the new firmware

5b. Upload — XIAO ESP32-S3 Sense (native USB)

Plug in, select the board, Sketch → Upload. No jumper needed. Enable USB CDC On Boot so Serial works over USB.
6. Verify on Serial Monitor (115200 baud)
text

=== Bipod ESP32 Camera ===
[SD] Mounted! Total: 122103 MB, Free: 122100 MB
[STATE] prev: last_epoch=0 sync_epoch=0 reboots_since_sync=0 total_boots=0 prev_boot=unknown
[SYS] Hostname: esp32cam-ABCD
[WIFI] Connected! IP: 192.168.30.101 | HTTP: http://192.168.30.101/
[NTP] Synced! Local time: 2026-12-05 15:45:23 NZDT

If you see [CAM] Init failed: 0x105 → PSRAM is not enabled (Step 3).
If you see Sketch too big → Partition Scheme is not Huge APP (Step 3).
PlatformIO (alternative)
ini

[env:ai-thinker]
platform = espressif32@^6.5.0
board = esp32cam
framework = arduino
monitor_speed = 115200
board_build.partitions = huge_app.csv
build_flags =
    -DBOARD_AI_THINKER
    -DFALLBACK_INTERVAL_MS=20000UL
    -DCAM_FRAMESIZE=FRAMESIZE_HD
    -DCAM_JPEG_QUALITY=12
    -DFORCE_WPA3_PMF=false

[env:xiao-sense]
platform = espressif32@^6.5.0
board = esp32-s3-devkitc-1
framework = arduino
board_build.partitions = huge_app.csv
board_build.arduino.memory_type = qio_opi
build_flags =
    -DBOARD_XIAO_ESP32S3_SENSE
    -DFALLBACK_INTERVAL_MS=20000UL
    -DCAM_FRAMESIZE=FRAMESIZE_HD

SD card setup

FAT32 with 64 KB clusters. Most SD cards 64 GB and larger ship as exFAT and will not mount on the ESP32. Reformat before use:

Linux:
bash

sudo umount /dev/sdX1 2>/dev/null
sudo mkfs.fat -F 32 -s 64 /dev/sdX1

Windows: use fat32format or Rufus. The built-in Windows formatter caps FAT32 at 32 GB and won't work.

macOS: sudo newfs_msdos -F 32 -c 128 /dev/diskN

At boot, the firmware prints the detected card size. If a 128 GB card reports 32 GB or 0 MB, the format is wrong — reformat with -s 64.
Folder layout
text

/
├── bipod-state.txt              # persistent time/reboot state
├── 2026-12-05/                  # date folder (NTP or estimate)
│   ├── 15-45-23_0001.jpg
│   └── 15-45-43_2345.jpg
└── boot_12345/                  # fallback if no time estimate available
    ├── img_000001.jpg
    └── img_000002.jpg

When the card reaches MIN_FREE_SPACE_MB (default 250 MB) free, the firmware deletes the alphabetically-oldest folder that isn't the current boot folder or the currently-open folder. It deletes until 4× the trigger threshold is free, so cleanup runs rarely instead of churning every minute.
Wiring for AI-Thinker SD (SD_MMC 1-bit mode)

The AI-Thinker wiring uses SD_MMC in 1-bit mode — no external SD reader needed, the card slot is on the back of the board. If your board has a separate SD header, GPIO 2 (D0), GPIO 14 (CLK), GPIO 15 (CMD) are the standard pins.
Wiring for XIAO Sense SD (SPI)

The XIAO Sense SD slot is on the expansion board. Pins are SCK=7, MISO=8, MOSI=9, CS=21. The firmware calls SPI.begin(7, 8, 9, 21) before SD.begin(21, SPI, 40 MHz). Do not change SPI.begin() argument order — the default pin order silently fails to mount.
Persistent time (survives reboot)

The firmware maintains /bipod-state.txt on SD:
text

last_epoch=1764899100
last_iso=2026-12-05T15:45:00
sync_epoch=1764892800
reboots_since_sync=3
total_boots=42
last_boot_reason=ntp_active

On every boot:

    Read the state file

    Seed the system clock with last_epoch + REBOOT_OVERHEAD_S (default 3 s)

    Increment reboots_since_sync and total_boots

    Attempt NTP. On success: reset reboots_since_sync=0, write state.

Why this matters: without NTP, getLocalTime() would return 1970 or fail. With state recovery, folders stay /YYYY-MM-DD/ and filenames stay HH-MM-SS_xxxx.jpg, even on a firewalled camera VLAN.

Tune REBOOT_OVERHEAD_S after a test reboot:

    last_epoch in /status before reboot

    actual wall time when /status comes back

    set REBOOT_OVERHEAD_S to the measured delta (typically 3–5 s)

Accuracy: ±3 s per reboot, ±20 ppm drift per hour while running. Fine for daily folders, not for forensic timestamps.
NTP behavior

The firmware queries NTP in three phases:

    Boot sync — one configTzTime() call, then up to 8 × 500 ms polls.

    Retry while unsynced — every 60 s until a sync succeeds.

    Refresh while synced — every 60 min (3600 s).

Total steady-state NTP traffic: one query per hour. That's 24 queries/day — negligible for any local NTP server. Don't set the refresh below ~15 minutes; there's no accuracy benefit.

If you want to override the interval:
cpp

#define NTP_REFRESH_INTERVAL_MS  (3600UL * 1000UL)  // 1 hour

Wi-Fi TX power

The firmware does not currently set TX power, so the ESP32 uses its default (~20 dBm). To reduce power consumption and self-interference, add to setup() right after WiFi.begin():
cpp

// 60 * 0.25 dBm = 15 dBm
esp_wifi_set_max_tx_power(60);
int8_t actual = 0;
esp_wifi_get_max_tx_power(&actual);
Serial.printf("[WIFI] TX power: %.2f dBm\n", actual * 0.25);

dBm	Value	Use case
10	40	Small room, close to AP
15	60	Default safe choice — through 1–2 walls
17	68	Outdoor / concrete walls
20	80	Max, but risks PA saturation on some boards

For regulatory correctness in NZ, also set the country code before WiFi.begin():
cpp

wifi_country_t country = {
    .cc = "NZ", .schan = 1, .nchan = 13,
    .max_tx_power = 60, .policy = WIFI_COUNTRY_POLICY_MANUAL,
};
esp_wifi_set_country(&country);

Monitor RSSI via /status — -60 to -70 dBm is the sweet spot.
Known limitations

    AI-Thinker SD pin contention: microSD shares pins with the flash LED. Use SD_MMC.begin("/sdcard", true) (1-bit mode) and a solid 5 V 2 A supply. Brownouts cause SD corruption and unexpected reboots.

    PSRAM frame contention: UXGA / SXGA with multiple clients plus SD writes may drop frames. HD or SVGA is safe for 6 clients.

    /jpg fallback: if PSRAM is exhausted, /jpg returns HTTP 503 rather than risk fragmentation. Reduce resolution or clients.

    No exFAT: SD cards must be FAT32. exFAT requires replacing the SD driver.

    No OTA: the Huge APP partition scheme disables OTA. Re-flash via serial each update.

Related AI BIPOD projects

    bipod-rknn — batch video event extraction on RKNN NPU boards (Rockchip RK3568/RK3588)

    bipod-ov — batch image sorting on OpenVINO CPU/iGPU

    bipod-live — supervised multi-camera recorder with pre-event buffers and SQLite archive

bipod-cam feeds them via MJPEG (live) or saved SD timelapse folders (batch).
License & acknowledgements

    bipod-cam additions: Apache 2.0 — see LICENSE

    Upstream FreeRTOS MJPEG multi-client server: based on esp32-cam-mjpeg-multiclient by Anatoli Arkhipenko, BSD 3-Clause — see LICENSE-BSD-3-Clause

Special thanks to Anatoli Arkhipenko for the FreeRTOS multi-client architecture, Espressif for the ESP32 camera drivers, and the open-source community.

Known Experimental Limitations

• SD Card + Wi-Fi Pin Contention: On AI-Thinker ESP32-CAM boards, microSD (1-bit vs 4-bit MMC mode) shares pins with the onboard flash LED and can cause brownouts if your 5V power supply is weak. Use SD_MMC.begin("/sdcard", true) (1-bit mode) and a solid 5V 2A power supply.
• PSRAM Frame Contention: High resolutions (UXGA / SXGA) with multiple simultaneous stream clients plus SD writes may drop frames under heavy load.

---

# Related AI BIPOD Projects

| Project | Purpose |
|----------|----------|
| **bipod-rknn** | Batch video event extraction using Rockchip RK3568/RK3588 NPUs |
| **bipod-live** | Multi-camera supervised event recorder with pre-event buffering and SQLite archive |
| **bipod-ov** | OpenVINO-powered image classification and sorting on CPUs and iGPUs |

**BIPOD-CAM** provides live MJPEG streams and timelapse image sources for the wider AI BIPOD ecosystem.

---

# License

### BIPOD-CAM additions

Licensed under the Apache License 2.0.

See:

- `LICENSE`

### Upstream MJPEG Multi-Client Server

Based on the excellent **esp32-cam-mjpeg-multiclient** project by **Anatoli Arkhipenko**.

Licensed under the BSD 3-Clause License.

See:

- `LICENSE-BSD-3-Clause`

---

# Acknowledgements

BIPOD-CAM would not exist without the efforts of many individuals and communities within the open-source ecosystem.

Special thanks to:

- **Anatoli Arkhipenko** for the original FreeRTOS-based multi-client ESP32-CAM streaming architecture.
- **Espressif Systems** for the ESP32 platform, camera drivers, Arduino support, and FreeRTOS integration.
- The wider **ESP32**, **Arduino**, **FreeRTOS**, and **Open Source** communities for countless examples, documentation, bug reports, and shared knowledge.

Additional thanks to the AI assistants that helped accelerate development, experimentation, troubleshooting, documentation, and code review throughout the project:

- **Microsoft Copilot**
- **ChatGPT**
- **DeepSeek**

These tools were invaluable for brainstorming, researching edge cases, reviewing firmware behaviour, improving documentation, and helping turn ideas into working prototypes.


Future Reliability Improvements
Memory & PSRAM
Log largest available PSRAM block hourly.
Compare largest-block size against total free PSRAM.
Investigate fixed-size JPEG buffers.
Verify no long-term PSRAM fragmentation occurs.
Diagnostics
Log reset reason on boot.
Expose reset reason in /status.
Track camera capture failures.
Track SD remount count.
Track WiFi reconnect count.
Long-Term Testing
Verify 30+ day uptime.
Verify SD hot-removal recovery.
Verify power outage recovery.
Verify NTP recovery after extended network outage.



---

# Disclaimer

BIPOD-CAM is an experimental camera firmware intended for lawful, ethical, and responsible use.

Users are solely responsible for complying with all applicable laws, regulations, privacy requirements, and consent obligations within their jurisdiction. This includes, but is not limited to, laws relating to video recording, surveillance, workplace monitoring, public-space monitoring, data retention, wireless networking, and the collection or storage of images.

The authors and contributors make no guarantees regarding fitness for any particular purpose, reliability, accuracy, security, regulatory compliance, or suitability for production, commercial, or safety-critical environments. This software is provided **"AS IS"**, without warranty of any kind, express or implied.

BIPOD-CAM is not intended for use in life-safety systems, security systems where failure could result in injury or loss, law-enforcement activities, military applications, or any environment where malfunction could pose a risk to people, property, animals, or critical infrastructure.

By using this software, you acknowledge that you assume all risks associated with its installation, configuration, deployment, and operation.

**If you deploy cameras, respect people's privacy. Record responsibly, comply with local laws, and obtain consent where required.**

---

*BIPOD-CAM is an independent open-source project created for experimentation, learning, home automation, edge AI research, and maker applications. It is not affiliated with or endorsed by Espressif Systems, Microsoft, OpenAI, DeepSeek, Rockchip, Intel, or any other third-party organisation referenced within this repository.*
