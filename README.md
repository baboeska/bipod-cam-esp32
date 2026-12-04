<img width="1280" height="640" alt="bipodlogo" src="https://github.com/user-attachments/assets/eb52990d-6c26-4d07-9b8a-bf34c2a8066f" />

##BIPOD-CAM

⚠️ EXPERIMENTAL / IN DEVELOPMENT: This firmware is an active work-in-progress prototype. Expect rough edges, breaking changes, and hardware quirks while FreeRTOS task timing, PSRAM buffering, and SD-card timelapse stability are being tuned. Provided without warranty—use at your own risk!
Multi-Client FreeRTOS MJPEG Streaming + Timelapse Capture for ESP32-CAM
Part of AI BIPOD — lightweight experimental firmware turning inexpensive ESP32-CAM boards into multi-client live camera nodes and standalone SD-card timelapse cameras ready for downstream AI sorting with bipod-rtx or bipod-ov.
Built upon Anatoli Arkhipenko's FreeRTOS multi-client MJPEG server (esp32-cam-mjpeg-multiclient), adding scheduled timelapse capture alongside live multi-client streaming.

Features

• Multi-Client MJPEG Streaming: Streams simultaneously to up to 10 connected clients (Bipod Live, Frigate, VLC, or web browsers) using FreeRTOS tasks, queues, and PSRAM frame buffering.
• Built-in Timelapse Capture: Periodically saves timestamped/numbered JPEG frames to microSD without blocking active MJPEG stream clients.
• Hardware Support: AI-Thinker ESP32-CAM, ESP-EYE, and common OV2640 ESP32 camera boards.
• AI BIPOD Ready: Designed to feed live MJPEG streams directly into bipod-rtx-live.py / bipod-live.py, or batch-sort saved timelapse SD card folders using bipod-rtx.py / bipod-ov-images.py.

Quick Setup (Arduino IDE / PlatformIO)

1. Board Settings (Arduino IDE):
	• Board: AI Thinker ESP32-CAM (or ESP32 Dev Module)
	• PSRAM: Enabled (required for smooth multi-client buffering & higher resolutions)
	• Partition Scheme: Huge APP (3MB No OTA / 1MB SPIFFS)
2. Configure Wi-Fi & Timelapse Interval:
	• Open the sketch and set your SSID, PASSWORD, and timelapse interval (TIMELAPSE_INTERVAL_MS).
3. Flash & Connect:
	• Upload to your ESP32-CAM and open the Serial Monitor at 115200 baud to view the assigned IP address.
	• Live Stream URL: http://<esp32-ip>/mjpeg/1
	• Single Snapshot URL: http://<esp32-ip>/jpg

Known Experimental Limitations

• SD Card + Wi-Fi Pin Contention: On AI-Thinker ESP32-CAM boards, microSD (1-bit vs 4-bit MMC mode) shares pins with the onboard flash LED and can cause brownouts if your 5V power supply is weak. Use SD_MMC.begin("/sdcard", true) (1-bit mode) and a solid 5V 2A power supply.
• PSRAM Frame Contention: High resolutions (UXGA / SXGA) with multiple simultaneous stream clients plus SD writes may drop frames under heavy load.

License & Acknowledgements

• Your bipod-cam additions: Licensed under Apache 2.0 (see LICENSE).
• Upstream FreeRTOS MJPEG Multi-Client Server: Based on esp32-cam-mjpeg-multiclient by Anatoli Arkhipenko, licensed under the BSD 3-Clause License (see LICENSE-BSD-3-Clause).
Special thanks to Anatoli Arkhipenko for the FreeRTOS multi-client streaming architecture, Espressif for the ESP32 camera drivers, and the open-source community.
