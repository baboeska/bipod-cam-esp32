#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <time.h>
#include <sys/time.h>
#include <algorithm>
#include <vector>
#include "esp_sntp.h"
#include "esp_wifi.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define BOARD_AI_THINKER

// ==========================================
// 1. WIFI, IDENTITY & NETWORK SETTINGS
// ==========================================
const char* WIFI_SSID       = "yours";
const char* WIFI_PASSWORD   = "yours";
const char* DEVICE_HOSTNAME = "";   // "" = auto "esp32cam-XXXX" from MAC

#define USE_STATIC_IP       false
IPAddress STATIC_IP         (192, 168, 30, 101);
IPAddress STATIC_GATEWAY    (192, 168, 30, 1);
IPAddress STATIC_SUBNET     (255, 255, 255, 0);
IPAddress STATIC_DNS1       (192, 168, 30, 1);

// Set true only if your AP supports WPA3-SAE + 802.11w PMF.
#define FORCE_WPA3_PMF      true

// ==========================================
// 2. NTP & NZ TIMEZONE
// ==========================================
const char* NTP_PRIMARY     = "192.168.30.1";
const char* NTP_SECONDARY   = "nz.pool.ntp.org";
const char* TZ_INFO         = "NZST-12NZDT,M9.5.0,M4.1.0/3";

// Periodic NTP refresh while running (once per hour is plenty; drift is tiny)
#define NTP_REFRESH_INTERVAL_MS  (3600UL * 1000UL)

// ==========================================
// 3. STREAM, HTTP, SD & WATCHDOG
// ==========================================
#define HTTP_PORT               80
#define STREAM_PORT             81
#define MAX_CLIENTS             6
#define MIN_FREE_SPACE_MB       250
#define WDT_TIMEOUT_S           30
#define REBOOT_INTERVAL_MS      (14ULL * 24ULL * 3600ULL * 1000ULL)

// Timelapse interval (default 60 s)

// ============================================================
// RTC DRIFT — REFERENCE GUIDE
// ============================================================
// Probable time drift since the last NTP sync, assuming the
// ESP32's internal RTC runs at ~50 ppm (typical indoors, ~20–25 °C).
// Worst case at temperature extremes (~150 ppm) is ~3× these values.
//
// Drift is roughly linear between syncs, so with hourly NTP
// refresh (NTP_REFRESH_INTERVAL_MS = 3600 s) you sit at ~0.2 s.
// The larger values only apply if NTP stops reaching the device.
//
//  Time since     Probable      Wall-clock
//  last NTP       drift         error
//  -----------    ---------     -----------
//    1 hour       0.18 s        180 ms   ← normal refresh interval
//    2 hours      0.36 s        360 ms
//    6 hours      1.08 s        1.1 s
//   12 hours      2.16 s        2.2 s
//   24 hours      4.32 s        4.3 s
//    3 days      12.96 s        13 s
//    7 days      30.2 s         30 s
//   30 days     129.6 s         2 min 10 s   ← 2-min bound crossed
//   90 days     388.8 s         6 min 29 s
//
// Practical reading:
//   - NTP working hourly → sub-second, always.
//   - NTP down for days  → still inside 2 minutes.
//   - NTP down ~1 month  → crosses 2 minutes; /status reports
//                          time_source:"estimate" so you know.
//   - NTP down 3 months  → ~6.5 min out, still flagged estimate.
//
// The device never silently lies: if NTP has not synced since
// boot, /status → time_source is "estimate" (from SD-carried
// last_epoch) or "unset" (first boot, no state file).
// ============================================================

// Camera defaults
#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE           FRAMESIZE_UXGA
#endif
#ifndef CAM_JPEG_QUALITY
#define CAM_JPEG_QUALITY        12               // 0-63, lower = better
#endif


// ---- Timelapse ----
// ============================================================
// TIMELAPSE INTERVAL — REFERENCE GUIDE
// ============================================================
// Assumptions: FRAMESIZE_UXGA, JPEG_QUALITY 12, ~180 KB/frame
// average (day/night mix). Usable capacity ≈ nominal × 0.92
// (FAT32 slack + MIN_FREE_SPACE_MB reserve).
//
// Read this table as: "if I run for THIS LONG on THIS CARD,
// what interval fills it?"  Longer run → longer interval.
// Bigger card → shorter interval.
//
// All values in SECONDS.
//
//                | 2 weeks | 1 month | 3 months | 6 months | 1 year
//   -------------+---------+---------+----------+----------+---------
//    8 GB (7.4)  |   30    |   60    |   180    |   360    |   720
//   16 GB (14.8) |   15    |   30    |    90    |   180    |   360
//   32 GB (29.8) |   10*   |   15    |    45    |    90    |   180
//   64 GB (59.6) |   10*   |   10*   |    22    |    45    |    90
//  128 GB (119)  |   10*   |   10*   |    11    |    22    |    45
//
//   * = capacity allows a shorter interval, but the AI-Thinker
//       can't sustain it (35 ms capture loop + 200 ms SD writer
//       loop), and FAT32 file-count limits bite. ~10 s is the
//       practical floor for this hardware.
//
// Sanity checks:
//   30 s on 128 GB over 1 month  → ~15 GB used (~12%) — lots of headroom
//   30 s on 128 GB over 3 months → ~45 GB used (~38%) — comfortable
//   30 s on  32 GB over 1 month  → ~15 GB used (~50%) — fine
//   30 s on   8 GB over 1 month  → ~15 GB needed, card is ~7 GB → ring buffer purges
//
// Current setting: 30 s — suits 128 GB over ~3 months, or
// 32 GB over ~1 month. Conservative for 128 GB/1 month (uses
// only ~12%), which is fine if you value headroom over density.
// ============================================================

// ============================================================
// SD CARD TESTING & FORMATTING — REFERENCE (Linux)
// ============================================================
// TESTING (do this BEFORE trusting a card):
//   Install F3:    sudo apt install f3        (or dnf/pacman)
//   Identify card: lsblk                      (find e.g. /dev/sdb)
//   WARNING: the following DESTROYS all data on the card.
//   Write test:    sudo f3write /media/$USER/CARD
//   Verify test:   sudo f3read  /media/$USER/CARD
//   If f3read reports any corrupted sectors, the card is bad —
//   do not use it for timelapse. A "dodgy" card that passes F3
//   is probably fine; one that fails will silently corrupt images.
//
// FORMATTING (FAT32, 64 KB clusters — required for >32 GB cards):
//   Unmount first: sudo umount /dev/sdb1
//   Format:        sudo mkfs.fat -F 32 -s 128 -n TIMELAPSE /dev/sdb1
//                  (-F 32 = FAT32, -s 128 = 128 sectors × 512 B = 64 KB
//                   clusters, -n = volume label)
//   Note: cards ≤32 GB can use default cluster size (-s omitted), but
//   64 KB clusters are still recommended for many small JPEGs — they
//   reduce FAT table churn at the cost of ~32 KB slack per file.
//   For 128 GB cards, 64 KB clusters are mandatory: FAT32 with smaller
//   clusters cannot address the full capacity.
//
// WINDOWS: H2testw (test) + guiformat/FAT32 Format (format, 64 KB).
// ============================================================

//Edit FALLBACK_INTERVAL_S to configure timelapse frequency.

// Timelapse interval (default 30 s)
#ifndef FALLBACK_INTERVAL_S
#define FALLBACK_INTERVAL_S     30
#endif
#define FALLBACK_INTERVAL_MS    (FALLBACK_INTERVAL_S * 1000UL)


// ==========================================
// 4. BOARD PINOUTS
// ==========================================
#if !defined(BOARD_AI_THINKER) && !defined(BOARD_XIAO_ESP32S3_SENSE)
  #error "Define BOARD_AI_THINKER or BOARD_XIAO_ESP32S3_SENSE in build flags"
#endif

#if defined(BOARD_AI_THINKER)
  #include "SD_MMC.h"
  #define SD_FS SD_MMC
  #define BOARD_NAME        "AI_THINKER_ESP32_CAM"
  #define PWDN_GPIO_NUM     32
  #define RESET_GPIO_NUM    -1
  #define XCLK_GPIO_NUM      0
  #define SIOD_GPIO_NUM     26
  #define SIOC_GPIO_NUM     27
  #define Y9_GPIO_NUM       35
  #define Y8_GPIO_NUM       34
  #define Y7_GPIO_NUM       39
  #define Y6_GPIO_NUM       36
  #define Y5_GPIO_NUM       21
  #define Y4_GPIO_NUM       19
  #define Y3_GPIO_NUM       18
  #define Y2_GPIO_NUM        5
  #define VSYNC_GPIO_NUM    25
  #define HREF_GPIO_NUM     23
  #define PCLK_GPIO_NUM     22
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
  #include "FS.h"
  #include "SD.h"
  #include "SPI.h"
  #define SD_FS SD
  #define BOARD_NAME        "XIAO_ESP32S3_SENSE"
  #define SD_CS_PIN         21
  #define SD_SCK_PIN         7
  #define SD_MISO_PIN        8
  #define SD_MOSI_PIN        9
  #define PWDN_GPIO_NUM     -1
  #define RESET_GPIO_NUM    -1
  #define XCLK_GPIO_NUM     10
  #define SIOD_GPIO_NUM     40
  #define SIOC_GPIO_NUM     39
  #define Y9_GPIO_NUM       48
  #define Y8_GPIO_NUM       11
  #define Y7_GPIO_NUM       12
  #define Y6_GPIO_NUM       14
  #define Y5_GPIO_NUM       16
  #define Y4_GPIO_NUM       18
  #define Y3_GPIO_NUM       17
  #define Y2_GPIO_NUM       15
  #define VSYNC_GPIO_NUM    38
  #define HREF_GPIO_NUM     47
  #define PCLK_GPIO_NUM     13
#endif

// ==========================================
// 5. PERSISTENT TIME STATE (survives reboot via SD)
// ==========================================
#define STATE_FILE              "/bipod-state.txt"
#define REBOOT_OVERHEAD_S       3       // tune after testing: 2-5 s typical
#define STATE_MIN_INTERVAL_S    60     // write state file at most once per min
#define STATE_MIN_INTERVAL_MS   (STATE_MIN_INTERVAL_S * 1000UL)

struct TimeState {
    time_t   last_epoch         = 0;
    time_t   sync_epoch         = 0;
    uint32_t reboots_since_sync = 0;
    uint32_t total_boots        = 0;
    char     last_boot_reason[16] = "unknown";
};

static TimeState         g_state;
static SemaphoreHandle_t stateMutex = NULL;
static unsigned long     lastStateWriteMs = 0;

// ==========================================
// 6. GLOBALS
// ==========================================
WebServer  httpServer(HTTP_PORT);
WiFiServer streamServer(STREAM_PORT);
WiFiClient activeClients[MAX_CLIENTS];

SemaphoreHandle_t frameMutex = NULL;
uint8_t* sharedJpegBuf = NULL;
size_t   sharedJpegLen = 0;
size_t   sharedJpegCap = 0;
uint32_t frameCounter  = 0;

SemaphoreHandle_t sdMutex = NULL;
uint8_t* sdSnapBuf = NULL;
size_t   sdSnapLen = 0;
size_t   sdSnapCap = 0;
volatile bool sdSnapPending = false;

bool     sdReady = false;
volatile bool sdEjected = false;   // true = user asked for safe eject; block auto-remount
bool tryRemountSD();
bool     ntpSynced = false;
bool     ntpSuccessSinceBoot = false;
uint32_t bootFolderId = 0;
uint32_t snapCount = 0;
uint32_t totalSavedSnaps = 0;
uint64_t scheduledRebootMs = REBOOT_INTERVAL_MS;
unsigned long lastTimelapseQueueMs = 0;
unsigned long lastWifiCheckMs = 0;
unsigned long lastNtpRetryMs = 0;
unsigned long lastNtpRefreshMs = 0;

char lastUsedFolder[32] = "";

static const char* STREAM_HEADER =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
  "Access-Control-Allow-Origin: *\r\n\r\n";

static const char* FRAME_HEADER =
  "--frame\r\n"
  "Content-Type: image/jpeg\r\n"
  "Content-Length: %u\r\n\r\n";

// ==========================================
// 7. TIME STATE PERSISTENCE
// ==========================================
bool readTimeState() {
    if (!sdReady) return false;
    File f = SD_FS.open(STATE_FILE, FILE_READ);
    if (!f) return false;
    size_t n = f.size();
    if (n == 0 || n > 512) { f.close(); return false; }
    String content;
    content.reserve(n + 1);
    while (f.available()) content += (char)f.read();
    f.close();

    auto extract = [&](const char* key, String& out) -> bool {
        String k = String(key) + "=";
        int p = content.indexOf(k);
        if (p < 0) return false;
        int e = content.indexOf('\n', p);
        if (e < 0) e = content.length();
        out = content.substring(p + k.length(), e);
        out.trim();
        return true;
    };

    String v;
    if (extract("last_epoch",         v)) g_state.last_epoch         = (time_t)strtoll(v.c_str(), nullptr, 10);
    if (extract("sync_epoch",         v)) g_state.sync_epoch         = (time_t)strtoll(v.c_str(), nullptr, 10);
    if (extract("reboots_since_sync", v)) g_state.reboots_since_sync = (uint32_t)strtoul(v.c_str(), nullptr, 10);
    if (extract("total_boots",        v)) g_state.total_boots        = (uint32_t)strtoul(v.c_str(), nullptr, 10);
    if (extract("last_boot_reason",   v)) {
        strncpy(g_state.last_boot_reason, v.c_str(), sizeof(g_state.last_boot_reason) - 1);
        g_state.last_boot_reason[sizeof(g_state.last_boot_reason) - 1] = '\0';
    }
    if (extract("last_folder", v)) {
    strncpy(lastUsedFolder, v.c_str(), sizeof(lastUsedFolder) - 1);
    lastUsedFolder[sizeof(lastUsedFolder) - 1] = '\0';
    }
    return true;
}

bool writeTimeState(const char* boot_reason) {
    if (!sdReady) return false;
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(2000)) != pdTRUE) return false;

    time_t now_epoch = 0;
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        now_epoch = mktime(&timeinfo);
    }
    // If we have no NTP and only an approximation, carry it forward
    if (now_epoch == 0 && g_state.last_epoch > 0) {
        now_epoch = g_state.last_epoch + REBOOT_OVERHEAD_S;
    }

    char iso[24] = "?";
    if (now_epoch > 0) {
        struct tm tmv;
        localtime_r(&now_epoch, &tmv);
        strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%S", &tmv);
    }

    char buf[384];
    int n = snprintf(buf, sizeof(buf),
        "last_epoch=%lld\n"
        "last_iso=%s\n"
        "sync_epoch=%lld\n"
        "reboots_since_sync=%lu\n"
        "total_boots=%lu\n"
        "last_boot_reason=%s\n"
        "last_folder=%s\n",
        (long long)now_epoch, iso,
        (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        (unsigned long)g_state.total_boots,
        boot_reason ? boot_reason : "unknown",
        lastUsedFolder);
        

    char tmp[48];
    snprintf(tmp, sizeof(tmp), "%s.tmp", STATE_FILE);

    File f = SD_FS.open(tmp, FILE_WRITE);
    bool ok = false;
    if (f && n > 0) {
        size_t w = f.write((const uint8_t*)buf, (size_t)n);
        f.close();
        ok = (w == (size_t)n) && SD_FS.rename(tmp, STATE_FILE);
        if (!ok) SD_FS.remove(tmp);
    }
    if (ok) {
        g_state.last_epoch = now_epoch;
    }
    xSemaphoreGive(stateMutex);
    return ok;
}

time_t approximateEpoch() {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        return mktime(&timeinfo);
    }
    if (g_state.last_epoch > 0) {
        return g_state.last_epoch + REBOOT_OVERHEAD_S;
    }
    return 0;
}

void persistBeforeReboot(const char* reason) {
    if (sdReady) {
        writeTimeState(reason);
    }
}

// ==========================================
// 8. NTP SYNC
// ==========================================
void triggerNtpSync(bool waitBriefly) {
    if (WiFi.status() != WL_CONNECTED) return;
    Serial.printf("[NTP] Requesting time from %s / %s...\n", NTP_PRIMARY, NTP_SECONDARY);
    configTzTime(TZ_INFO, NTP_PRIMARY, NTP_SECONDARY);

    if (waitBriefly) {
        struct tm timeinfo;
        for (int i = 0; i < 8; i++) {
            esp_task_wdt_reset();
            if (getLocalTime(&timeinfo, 500) && timeinfo.tm_year > (2024 - 1900)) {
                ntpSynced = true;
                ntpSuccessSinceBoot = true;
                g_state.sync_epoch = time(nullptr);
                g_state.reboots_since_sync = 0;
                lastNtpRefreshMs = millis();
                writeTimeState("ntp_synced");
                char timeStr[32];
                strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S %Z", &timeinfo);
                Serial.printf("[NTP] Synced! Local time: %s\n", timeStr);
                return;
            }
        }
        Serial.println("[NTP] Still waiting for response (will retry in background)");
    }
}

void markNtpSuccessFromBackground() {
    // Called when getLocalTime() returns a real time after being unsynced.
    // The system NTP library syncs silently, so we detect success lazily.
    if (!ntpSynced) {
        struct tm timeinfo;
        if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
            ntpSynced = true;
            ntpSuccessSinceBoot = true;
            g_state.sync_epoch = time(nullptr);
            g_state.reboots_since_sync = 0;
            lastNtpRefreshMs = millis();
            writeTimeState("ntp_background_sync");
            Serial.printf("[NTP] Background sync detected, epoch=%lld\n",
                          (long long)g_state.sync_epoch);
        }
    }
}

// ==========================================
// 9. HTTP ENDPOINTS
// ==========================================
void handleHttpRoot() {
    String ip = WiFi.localIP().toString();
    String html =
                "<!DOCTYPE html><html><head><title>Bipod-Cam</title>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<style>body{font-family:sans-serif;background:#111;color:#eee;padding:16px}"
        "img{max-width:100%;border:1px solid #333;border-radius:6px}"
        "a{color:#58a6ff}"
        "button{background:#222;color:#eee;border:1px solid #555;border-radius:6px;"
        "padding:10px 16px;margin:4px;font-size:16px;cursor:pointer}"
        "button:active{background:#444}"
        "#msg{margin-top:8px;color:#8f8}</style></head><body>"
        "<h2>Bipod-Cam (" BOARD_NAME ")</h2>"
        "<p><a href='/jpg'>/jpg</a> | "
        "<a href='/trigger'>/trigger</a> | "
        "<a href='/status'>/status</a> | "
        "<a href='http://" + ip + ":" + String(STREAM_PORT) + "/'>:" + String(STREAM_PORT) + " (MJPEG)</a></p>"

        "<h3>SD Card</h3>"
        "<button onclick=\"act('/eject')\">Safe Eject</button>"
        "<button onclick=\"act('/remount')\">Remount</button>"
        "<div id='msg'></div>"

        "<img src='http://" + ip + ":" + String(STREAM_PORT) + "/' alt='Live Stream'/>"

        "<script>"
        "async function act(u){"
        "  document.getElementById('msg').textContent='working...';"
        "  try{"
        "    const r=await fetch(u);"
        "    const j=await r.json();"
        "    document.getElementById('msg').textContent=JSON.stringify(j);"
        "  }catch(e){"
        "    document.getElementById('msg').textContent='error: '+e;"
        "  }"
        "}"
        "</script>"
        "</body></html>";
    httpServer.send(200, "text/html", html);
}

void handleHttpJpg() {
    uint8_t* snapCopy = NULL;
    size_t   snapLen  = 0;

    if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (sharedJpegBuf && sharedJpegLen > 0) {
            snapCopy = (uint8_t*)heap_caps_malloc(sharedJpegLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (snapCopy) {
                memcpy(snapCopy, sharedJpegBuf, sharedJpegLen);
                snapLen = sharedJpegLen;
            }
        }
        xSemaphoreGive(frameMutex);
    }

    if (!snapCopy || snapLen == 0) {
        if (snapCopy) free(snapCopy);
        httpServer.send(503, "text/plain", "No frame available yet");
        return;
    }

    httpServer.sendHeader("Access-Control-Allow-Origin", "*");
    httpServer.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    httpServer.setContentLength(snapLen);
    httpServer.send(200, "image/jpeg", "");
    httpServer.sendContent((const char*)snapCopy, snapLen);
    free(snapCopy);
}

void handleHttpTrigger() {
    lastTimelapseQueueMs = millis() - FALLBACK_INTERVAL_MS;
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");
    httpServer.send(200, "application/json",
                    "{\"queued\":true,\"note\":\"fires within ~35ms\"}");
}

void handleHttpStatus() {
    int connectedClients = 0;
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (activeClients[i] && activeClients[i].connected()) connectedClients++;
    }

    uint64_t totalMB = 0;
    uint64_t freeMB  = 0;
    if (sdReady) {
        totalMB = (uint64_t)SD_FS.totalBytes() / (1024ULL * 1024ULL);
        uint64_t usedMB = (uint64_t)SD_FS.usedBytes() / (1024ULL * 1024ULL);
        freeMB = (totalMB > usedMB) ? (totalMB - usedMB) : 0;
    }

    char timeBuf[32] = "unsynced";
    struct tm timeinfo;
    time_t nowEpoch = 0;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        strftime(timeBuf, sizeof(timeBuf), "%Y-%m-%dT%H:%M:%S", &timeinfo);
        nowEpoch = mktime(&timeinfo);
    }

    const char* timeSource;
    if (ntpSuccessSinceBoot) timeSource = "ntp";
    else if (g_state.last_epoch > 0) timeSource = "estimate";
    else timeSource = "unset";

    uint64_t uptimeSec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
    char json[900];
    snprintf(json, sizeof(json),
        "{"
        "\"board\":\"%s\","
        "\"hostname\":\"%s\","
        "\"ip\":\"%s\","
        "\"stream_port\":%d,"
        "\"uptime_sec\":%llu,"
        "\"rssi_dbm\":%d,"
        "\"ntp_synced\":%s,"
        "\"local_time\":\"%s\","
        "\"current_epoch\":%lld,"
        "\"time_source\":\"%s\","
        "\"last_known_epoch\":%lld,"
        "\"sync_epoch\":%lld,"
        "\"reboots_since_sync\":%lu,"
        "\"total_boots\":%lu,"
        "\"prev_boot_reason\":\"%s\","
        "\"frame_counter\":%lu,"
        "\"active_clients\":%d,"
        "\"max_clients\":%d,"
        "\"sd_ready\":%s,"
        "\"sd_total_mb\":%llu,"
        "\"sd_free_mb\":%llu,"
        "\"saved_snapshots\":%lu,"
        "\"free_psram_kb\":%u"
        "}",
        BOARD_NAME,
        WiFi.getHostname(),
        WiFi.localIP().toString().c_str(),
        STREAM_PORT,
        (unsigned long long)uptimeSec,
        WiFi.RSSI(),
        ntpSynced ? "true" : "false",
        timeBuf,
        (long long)nowEpoch,
        timeSource,
        (long long)g_state.last_epoch,
        (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        (unsigned long)g_state.total_boots,
        g_state.last_boot_reason,
        (unsigned long)frameCounter,
        connectedClients,
        MAX_CLIENTS,
        sdReady ? "true" : "false",
        (unsigned long long)totalMB,
        (unsigned long long)freeMB,
        (unsigned long)totalSavedSnaps,
        (unsigned)(ESP.getFreePsram() / 1024)
    );

    httpServer.sendHeader("Access-Control-Allow-Origin", "*");
    httpServer.send(200, "application/json", json);
}

void handleHttpEject() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    if (!sdReady) {
        httpServer.send(200, "application/json",
                        "{\"ejected\":false,\"note\":\"SD not mounted\"}");
        return;
    }

    // 1. Stop new writes being queued
    sdEjected = true;

    // 2. Wait for the writer task to finish any in-flight write.
    //    It holds sdMutex while writing; grabbing it guarantees the write
    //    is complete (or that we wait for it).
    bool drained = false;
    for (int i = 0; i < 20; i++) {          // up to ~2 s
        if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            // Also wait out a queued snapshot so we don't drop one mid-write
            if (!sdSnapPending) {
                xSemaphoreGive(sdMutex);
                drained = true;
                break;
            }
            xSemaphoreGive(sdMutex);
        }
        delay(100);
    }

    if (!drained) {
        sdEjected = false;
        httpServer.send(503, "application/json",
                        "{\"ejected\":false,\"note\":\"writer busy, try again\"}");
        return;
    }

    // 3. Unmount. Flushes FAT metadata and powers down the SD interface.
#if defined(BOARD_AI_THINKER)
    SD_MMC.end();
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
    SD.end();
#endif

    sdReady = false;
    Serial.println("[SD] Safe eject complete — card can be removed");

    httpServer.send(200, "application/json",
                    "{\"ejected\":true,\"note\":\"card can be removed now\"}");
}

void handleHttpRemount() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    // Clear the eject flag so the monitor/helper will actually try.
    sdEjected = false;
    sdReady   = false;          // force a fresh mount attempt

    bool ok = tryRemountSD();
    if (ok) {
        httpServer.send(200, "application/json",
                        "{\"remounted\":true}");
    } else {
        httpServer.send(503, "application/json",
                        "{\"remounted\":false,\"note\":\"no card or mount failed\"}");
    }
}

// ==========================================
// 10. SD INIT, RING BUFFER, SNAPSHOT WRITE
// ==========================================
bool initSD() {
#if defined(BOARD_AI_THINKER)
    if (!SD_MMC.begin("/sdcard", true)) {
        Serial.println("[SD] AI-Thinker SD_MMC 1-bit mount failed");
        return false;
    }
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
    SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN, SPI, 40000000)) {
        Serial.println("[SD] XIAO S3 SPI SD mount failed");
        return false;
    }
#endif
    uint64_t totalMB = (uint64_t)SD_FS.totalBytes() / (1024ULL * 1024ULL);
    uint64_t usedMB  = (uint64_t)SD_FS.usedBytes()  / (1024ULL * 1024ULL);
    uint64_t freeMB  = (totalMB > usedMB) ? (totalMB - usedMB) : 0;
    Serial.printf("[SD] Mounted! Total: %llu MB, Free: %llu MB\n",
                  (unsigned long long)totalMB,
                  (unsigned long long)freeMB);
    if (totalMB < 100) {
        Serial.println("[SD] WARNING: card reports < 100 MB. If this is a large card, "
                       "reformat FAT32 with 64K clusters (mkfs.fat -F 32 -s 64).");
    }

    // Sweep any leftover .tmp files from a previous interrupted write
    File root = SD_FS.open("/");
    if (root && root.isDirectory()) {
        File f = root.openNextFile();
        while (f) {
            String name = String(f.name());
            bool isTmp = name.endsWith(".tmp");
            f.close();
            if (isTmp) {
                String full = name.startsWith("/") ? name : ("/" + name);
                SD_FS.remove(full);
                Serial.printf("[SD] Removed orphan %s\n", full.c_str());
            }
            f = root.openNextFile();
        }
        root.close();
    }
    return true;
}

void enforceRingBuffer() {
    if (!sdReady) return;
    uint64_t totalMB = (uint64_t)SD_FS.totalBytes() / (1024ULL * 1024ULL);
    uint64_t usedMB  = (uint64_t)SD_FS.usedBytes()  / (1024ULL * 1024ULL);
    uint64_t freeMB  = (totalMB > usedMB) ? (totalMB - usedMB) : 0;
    if (freeMB > MIN_FREE_SPACE_MB) return;

    // Delete until we have 4x the trigger threshold free (one pass, no churn)
    const uint64_t targetFreeMB = (uint64_t)MIN_FREE_SPACE_MB * 4;
    int safety = 10;

    while (freeMB < targetFreeMB && safety-- > 0) {
        char bootFolder[24];
        snprintf(bootFolder, sizeof(bootFolder), "/boot_%05lu",
                 (unsigned long)bootFolderId);

        std::vector<String> candidates;
        File root = SD_FS.open("/");
        if (!root || !root.isDirectory()) return;
        File entry = root.openNextFile();
        while (entry) {
            if (entry.isDirectory()) {
                String name = String(entry.name());
                if (!name.startsWith("/")) name = "/" + name;
                bool protectedFolder = (
                    name == "/System Volume Information" ||
                    name == String(bootFolder) ||
                    name == String(lastUsedFolder)
                );
                if (!protectedFolder) candidates.push_back(name);
            }
            entry.close();
            entry = root.openNextFile();
        }
        root.close();

        if (candidates.empty()) {
            Serial.println("[SD] Low space but no deletable folders found");
            return;
        }
        std::sort(candidates.begin(), candidates.end());
        String oldestDir = candidates.front();
        Serial.printf("[SD] Low space (%llu MB free). Purging: %s\n",
                      (unsigned long long)freeMB, oldestDir.c_str());

        std::vector<String> toDelete;
        File dir = SD_FS.open(oldestDir);
        if (!dir || !dir.isDirectory()) return;
        File f = dir.openNextFile();
        while (f) {
            String fname = String(f.name());
            String fPath = fname.startsWith("/") ? fname : (oldestDir + "/" + fname);
            toDelete.push_back(fPath);
            f.close();
            f = dir.openNextFile();
        }
        dir.close();

        for (const auto& p : toDelete) {
            SD_FS.remove(p);
            vTaskDelay(1);
        }
        SD_FS.rmdir(oldestDir);

        // Recompute free space for the loop condition
        totalMB = (uint64_t)SD_FS.totalBytes() / (1024ULL * 1024ULL);
        usedMB  = (uint64_t)SD_FS.usedBytes()  / (1024ULL * 1024ULL);
        freeMB  = (totalMB > usedMB) ? (totalMB - usedMB) : 0;
    }
}

void writeSnapshotToSD(const uint8_t* buf, size_t len) {
    if (!sdReady || !buf || len == 0) return;
    enforceRingBuffer();

    char folderPath[32];
    char filePath[96];
    struct tm timeinfo;

    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        // We have SOME time - either NTP or estimate. Use date folder either way.
        snprintf(folderPath, sizeof(folderPath), "/%04d-%02d-%02d",
                 timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday);
        if (!SD_FS.exists(folderPath)) SD_FS.mkdir(folderPath);
        snprintf(filePath, sizeof(filePath), "%s/%02d-%02d-%02d_%04lu.jpg",
                 folderPath, timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec,
                 (unsigned long)(millis() % 10000));
    } else {
        snprintf(folderPath, sizeof(folderPath), "/boot_%05lu",
                 (unsigned long)bootFolderId);
        if (!SD_FS.exists(folderPath)) SD_FS.mkdir(folderPath);
        snprintf(filePath, sizeof(filePath), "%s/img_%06lu.jpg",
                 folderPath, (unsigned long)snapCount++);
    }
    strncpy(lastUsedFolder, folderPath, sizeof(lastUsedFolder) - 1);
    lastUsedFolder[sizeof(lastUsedFolder) - 1] = '\0';

    char tmpPath[100];
    snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", filePath);

    File file = SD_FS.open(tmpPath, FILE_WRITE);
    if (!file) {
        Serial.printf("[SD] Could not open %s for write\n", tmpPath);
        sdReady = false;
        return;
    }
    size_t written = file.write(buf, len);
    file.close();
    if (written != len) {
        Serial.printf("[SD] Short write: %u/%u -> discarding\n",
                      (unsigned)written, (unsigned)len);
        SD_FS.remove(tmpPath);
        sdReady = false;
        return;
    }
    if (!SD_FS.rename(tmpPath, filePath)) {
        Serial.printf("[SD] Rename failed: %s -> %s\n", tmpPath, filePath);
        SD_FS.remove(tmpPath);
        sdReady = false;
        return;
    }
    totalSavedSnaps++;
}

// Attempt to (re)mount the SD card. Returns true on success.
// Safe to call repeatedly; cheap when already mounted.
bool tryRemountSD() {
    if (sdEjected) return false;   // ← new guard: user wants the card out
    if (sdReady) return true;

    // Debounce: only try every ~3 s
    static unsigned long lastAttempt = 0;
    if (millis() - lastAttempt < 3000) return false;
    lastAttempt = millis();

    Serial.println("[SD] Attempting (re)mount...");

#if defined(BOARD_AI_THINKER)
    // SD_MMC.begin() is safe to call again; it tears down and re-inits.
    SD_MMC.end();
    bool ok = SD_MMC.begin("/sdcard", true);
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
    SD.end();
    bool ok = SD.begin(SD_CS_PIN, SPI, 40000000);
#endif
    if (!ok) {
        Serial.println("[SD] Remount failed");
        return false;
    }

    // Verify the card actually responds (some wedged cards "mount" then fail)
    uint64_t total = SD_FS.totalBytes();
    if (total < 100ULL * 1024ULL * 1024ULL) {
        Serial.printf("[SD] Remount looked OK but total=%llu B — treating as failed\n",
                      (unsigned long long)total);
        return false;
    }

    // Fresh mount — reload persistent state so last_folder / last_epoch
    // reflect whatever card is now inserted.
    sdReady = true;
    readTimeState();

    Serial.printf("[SD] Remounted. Total=%llu MB, Free=%llu MB\n",
                  (unsigned long long)(total / (1024ULL * 1024ULL)),
                  (unsigned long long)((total - SD_FS.usedBytes()) / (1024ULL * 1024ULL)));

    sdReady = true;
    return true;
}



// ==========================================
// 11. CAMERA INIT
// ==========================================
bool initCamera() {
    camera_config_t config = {};

    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;
    config.frame_size = CAM_FRAMESIZE;
    config.xclk_freq_hz = 17000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.jpeg_quality = CAM_JPEG_QUALITY;
    config.fb_count     = 2;           
    config.fb_location  = CAMERA_FB_IN_PSRAM;
    config.grab_mode    = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&config);

    if (err != ESP_OK) {
        Serial.printf("[CAM] Init failed: 0x%x\n", err);
        return false;
    }

    Serial.println("[CAM] Initialisation successful");

    sensor_t* s = esp_camera_sensor_get();

    if (s) {
        Serial.printf("[CAM] Sensor PID: 0x%04X\n", s->id.PID);
        Serial.printf("[CAM] Sensor VER: 0x%04X\n", s->id.VER);
        Serial.printf("[CAM] Sensor MID: 0x%02X%02X\n",
              s->id.MIDH, s->id.MIDL);

        if (s->id.PID == OV5640_PID) {
            s->set_brightness(s, 1);
            s->set_saturation(s, 0);
        }
    } else {
        Serial.println("[CAM] WARNING: Sensor handle unavailable");
    }

    return true;
}


// ==========================================
// 12. FREERTOS TASKS
// ==========================================
void cameraCaptureTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    while (true) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        esp_task_wdt_reset();

        // 1. Publish to shared buffer
        if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
            if (fb->len > sharedJpegCap) {
                uint8_t* nb = (uint8_t*)heap_caps_realloc(sharedJpegBuf, fb->len + 2048,
                                                          MALLOC_CAP_SPIRAM);
                if (nb) { sharedJpegBuf = nb; sharedJpegCap = fb->len + 2048; }
            }
            if (sharedJpegBuf && fb->len <= sharedJpegCap) {
                memcpy(sharedJpegBuf, fb->buf, fb->len);
                sharedJpegLen = fb->len;
                frameCounter++;
            }
            xSemaphoreGive(frameMutex);
        }

        // 2. Timelapse copy
        if (sdReady && !sdEjected && !sdSnapPending &&
            (millis() - lastTimelapseQueueMs >= FALLBACK_INTERVAL_MS)) {
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                if (fb->len > sdSnapCap) {
                    uint8_t* nb = (uint8_t*)heap_caps_realloc(sdSnapBuf, fb->len + 2048,
                                                              MALLOC_CAP_SPIRAM);
                    if (nb) { sdSnapBuf = nb; sdSnapCap = fb->len + 2048; }
                }
                if (sdSnapBuf && fb->len <= sdSnapCap && !sdSnapPending) {
                    memcpy(sdSnapBuf, fb->buf, fb->len);
                    sdSnapLen = fb->len;
                    sdSnapPending = true;
                    lastTimelapseQueueMs = millis();
                }
                xSemaphoreGive(sdMutex);
            }
        }

        esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(35));
    }
}


void streamPushTask(void* pvParameters) {

    struct ClientTxState {
        bool sending = false;
        size_t headerOffset = 0;
        size_t jpegOffset = 0;
        size_t tailOffset = 0;
        size_t headerLen = 0;
        uint32_t frameId = 0;
        uint32_t lastProgressMs = 0;
        char header[96];
    };

    ClientTxState tx[MAX_CLIENTS];

    const char* FRAME_TAIL = "\r\n";
    const size_t TAIL_LEN = 2;
    const size_t CHUNK_SIZE = 1024;
    const uint32_t CLIENT_TIMEOUT_MS = 15000;

    uint8_t* localCopy = (uint8_t*)heap_caps_malloc(
        160 * 1024,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    size_t localCap = localCopy ? 160 * 1024 : 0;
    size_t localLen = 0;
    uint32_t currentFrameId = 0;

    if (!localCopy) {
        Serial.println("[STREAM] ERROR: PSRAM allocation failed");
    }

    Serial.println("[STREAM] Chunked streaming task started");

    while (true) {

        // ------------------------------------------
        // 1. ACCEPT NEW CLIENTS
        // ------------------------------------------

        if (streamServer.hasClient()) {

            WiFiClient newClient = streamServer.available();
            bool placed = false;

            for (int i = 0; i < MAX_CLIENTS; i++) {

                if (!activeClients[i] || !activeClients[i].connected()) {

                    if (activeClients[i]) {
                        activeClients[i].stop();
                    }

                    tx[i] = ClientTxState();

                    activeClients[i] = newClient;
                    activeClients[i].setNoDelay(true);

                    size_t headerSize = strlen(STREAM_HEADER);

                    size_t sent = activeClients[i].write(
                        (const uint8_t*)STREAM_HEADER,
                        headerSize
                    );

                    if (sent != headerSize) {
                        Serial.printf(
                            "[STREAM] Client %d: HTTP header failed\n", i
                        );
                        activeClients[i].stop();
                    } else {
                        Serial.printf(
                            "[STREAM] Client %d connected\n", i
                        );
                        placed = true;
                    }

                    break;
                }
            }

            if (!placed) {
                newClient.stop();
            }
        }

        // ------------------------------------------
        // 2. CHECK CONNECTED CLIENTS
        // ------------------------------------------

        bool anyClient = false;
        bool allIdle = true;

        for (int i = 0; i < MAX_CLIENTS; i++) {

            if (!activeClients[i]) continue;

            if (!activeClients[i].connected()) {
                activeClients[i].stop();
                tx[i] = ClientTxState();
                continue;
            }

            anyClient = true;

            if (tx[i].sending) {
                allIdle = false;
            }
        }

        if (!anyClient || WiFi.status() != WL_CONNECTED) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // ------------------------------------------
        // 3. UPDATE SHARED JPEG SNAPSHOT
        // Only replace when all clients are idle.
        // ------------------------------------------

        if (allIdle && frameMutex != NULL) {

            if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(15)) == pdTRUE) {

                if (frameCounter != currentFrameId &&
                    sharedJpegLen > 0 &&
                    sharedJpegBuf != NULL) {

                    if (sharedJpegLen > localCap) {

                        uint8_t* nb = (uint8_t*)heap_caps_realloc(
                            localCopy,
                            sharedJpegLen + 2048,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                        );

                        if (nb) {
                            localCopy = nb;
                            localCap = sharedJpegLen + 2048;
                        }
                    }

                    if (localCopy && sharedJpegLen <= localCap) {

                        memcpy(
                            localCopy,
                            sharedJpegBuf,
                            sharedJpegLen
                        );

                        localLen = sharedJpegLen;
                        currentFrameId = frameCounter;
                    }
                }

                xSemaphoreGive(frameMutex);
            }
        }

        // ------------------------------------------
        // 4. PROCESS EACH CLIENT INDEPENDENTLY
        // ------------------------------------------

        for (int i = 0; i < MAX_CLIENTS; i++) {

            WiFiClient& client = activeClients[i];
            ClientTxState& state = tx[i];

            if (!client || !client.connected()) {
                continue;
            }

            // Start sending the current snapshot.
            if (!state.sending && localLen > 0 &&
                state.frameId != currentFrameId &&
                currentFrameId != 0) {

                int hdrLen = snprintf(
                    state.header,
                    sizeof(state.header),
                    FRAME_HEADER,
                    (unsigned)localLen
                );

                if (hdrLen <= 0 ||
                    (size_t)hdrLen >= sizeof(state.header)) {
                    client.stop();
                    state = ClientTxState();
                    continue;
                }

                state.headerLen = (size_t)hdrLen;
                state.headerOffset = 0;
                state.jpegOffset = 0;
                state.tailOffset = 0;
                state.frameId = currentFrameId;
                state.lastProgressMs = millis();
                state.sending = true;
            }

            if (!state.sending) {
                continue;
            }

            // Disconnect clients that stop accepting data.
            if (millis() - state.lastProgressMs >
                CLIENT_TIMEOUT_MS) {

                Serial.printf(
                    "[STREAM] Client %d timed out\n", i
                );

                client.stop();
                state = ClientTxState();
                continue;
            }

            // --------------------------------------
            // Select the next segment to transmit.
            // --------------------------------------

            const uint8_t* data = NULL;
            size_t remaining = 0;
            uint8_t segment = 0;

            if (state.headerOffset < state.headerLen) {

                data = (const uint8_t*)state.header;
                data += state.headerOffset;

                remaining = state.headerLen - state.headerOffset;
                segment = 1;

            } else if (state.jpegOffset < localLen) {

                data = localCopy + state.jpegOffset;

                remaining = localLen - state.jpegOffset;
                segment = 2;

            } else if (state.tailOffset < TAIL_LEN) {

                data = (const uint8_t*)FRAME_TAIL;
                data += state.tailOffset;

                remaining = TAIL_LEN - state.tailOffset;
                segment = 3;

            } else {

                // Entire frame successfully queued.
                state.sending = false;

                Serial.printf(
                    "[STREAM] Client %d sent frame %lu (%u bytes)\n",
                    i,
                    (unsigned long)state.frameId,
                    (unsigned)localLen
                );

                continue;
            }

            // --------------------------------------
            // SEND A SMALL CHUNK
            // --------------------------------------

            size_t chunk = remaining;

            if (chunk > CHUNK_SIZE) {
              chunk = CHUNK_SIZE;
            }

            size_t written = client.write(data, chunk);

            if (written > 0) {

                state.lastProgressMs = millis();

                if (segment == 1) {
                    state.headerOffset += written;
                }
                else if (segment == 2) {
                    state.jpegOffset += written;
                }
                else if (segment == 3) {
                    state.tailOffset += written;
                }
            }
        }

        // Give the Wi-Fi stack and other tasks time to run.
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}



void sdWriterTask(void* pvParameters) {
    while (true) {
        if (sdSnapPending) {
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
                if (sdSnapPending && sdSnapBuf && sdSnapLen > 0) {
                    writeSnapshotToSD(sdSnapBuf, sdSnapLen);
                    sdSnapPending = false;
                }
                xSemaphoreGive(sdMutex);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void sdMonitorTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    int consecutiveFailures = 0;

    while (true) {
        esp_task_wdt_reset();

        if (!sdReady) {                          // ← outer if
            if (tryRemountSD()) {
                consecutiveFailures = 0;
            } else {
                consecutiveFailures++;
                if (consecutiveFailures >= 5) {
                    consecutiveFailures = 0;

                    // Cap reboot-recovery attempts...
                    static int rebootAttempts = 0;
                    static unsigned long lastRebootMs = 0;

                    if (millis() - lastRebootMs > 3600UL * 1000UL) {
                        rebootAttempts = 0;
                    }

                    if (rebootAttempts < 3) {
                        rebootAttempts++;
                        lastRebootMs = millis();
                        Serial.printf("[SD] Reboot recovery attempt %d/3\n", rebootAttempts);
                        persistBeforeReboot("sd_remount_failed");
                        delay(200);
                        ESP.restart();
                    } else {
                        Serial.println("[SD] Reboot cap reached — staying up with sdReady=false");
                        Serial.println("[SD] Insert a good card and hit /remount, or power cycle.");
                        vTaskDelay(pdMS_TO_TICKS(30000));
                    }
                }                                 // ← closes `if (consecutiveFailures >= 5)`
            }                                     // ← closes `else` of `if (tryRemountSD())`
        } else {                                  // ← outer `else` of `if (!sdReady)`
            // Periodic liveness check: if the card was pulled, totalBytes
            // will drop to 0 or the filesystem call will fail.
            if (SD_FS.totalBytes() == 0) {
                Serial.println("[SD] Card disappeared (totalBytes=0)");
                sdReady = false;
                consecutiveFailures = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// ==========================================
// 13. SETUP
// ==========================================
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Bipod ESP32 Camera ===");

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true,
    };
    esp_err_t wdtErr = esp_task_wdt_init(&wdt_cfg);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
        wdtErr = esp_task_wdt_reconfigure(&wdt_cfg);
    }
#else
    esp_err_t wdtErr = esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
    if (wdtErr != ESP_OK) Serial.printf("[SYS] WDT init: 0x%x\n", wdtErr);
    esp_task_wdt_add(NULL);

    frameMutex = xSemaphoreCreateMutex();
    sdMutex    = xSemaphoreCreateMutex();
    stateMutex = xSemaphoreCreateMutex();
    if (!frameMutex || !sdMutex || !stateMutex) {
        Serial.println("[FATAL] Mutex create failed");
        ESP.restart();
    }

    sdReady = initSD();

    // ---- Time state recovery ----
    if (sdReady) {
        bool had_state = readTimeState();
        Serial.printf("[STATE] prev: last_epoch=%lld sync_epoch=%lld "
                      "reboots_since_sync=%lu total_boots=%lu prev_boot=%s\n",
                      (long long)g_state.last_epoch,
                      (long long)g_state.sync_epoch,
                      (unsigned long)g_state.reboots_since_sync,
                      (unsigned long)g_state.total_boots,
                      g_state.last_boot_reason);
        if (had_state) {
            g_state.reboots_since_sync++;
            g_state.total_boots++;
            // Seed system clock with our estimate so folder naming works
            // even without NTP
            if (g_state.last_epoch > 0) {
                time_t estimate = g_state.last_epoch + REBOOT_OVERHEAD_S;
                struct timeval tv = { .tv_sec = estimate, .tv_usec = 0 };
                settimeofday(&tv, nullptr);
                Serial.printf("[STATE] seeded clock: ~%lld (prev + %ds)\n",
                              (long long)estimate, REBOOT_OVERHEAD_S);
            }
        } else {
            g_state.total_boots = 1;
        }
    }

    bootFolderId = esp_random() % 100000;
    uint64_t jitterMs = (uint64_t)(esp_random() % 3600ULL) * 1000ULL;
    scheduledRebootMs = (uint64_t)millis() + REBOOT_INTERVAL_MS + jitterMs;

//Chatgpt Debug Code

Serial.println("\n[MEM] Memory diagnostics:");

Serial.printf("[MEM] PSRAM detected: %s\n",
              psramFound() ? "YES" : "NO");

Serial.printf("[MEM] PSRAM total: %u KB\n",
              (unsigned)(ESP.getPsramSize() / 1024));

Serial.printf("[MEM] PSRAM free: %u KB\n",
              (unsigned)(ESP.getFreePsram() / 1024));

Serial.printf("[MEM] PSRAM largest block: %u KB\n",
              (unsigned)(
                  heap_caps_get_largest_free_block(
                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                  ) / 1024
              ));

Serial.printf("[MEM] Internal heap free: %u KB\n",
              (unsigned)(ESP.getFreeHeap() / 1024));

    if (!initCamera()) {
        Serial.println("[ERR] Camera init failed -> reboot in 10 s");
        persistBeforeReboot("camera_init_failed");
        delay(10000);
        ESP.restart();
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);

    char hostBuf[32];
    if (strlen(DEVICE_HOSTNAME) > 0) {
        snprintf(hostBuf, sizeof(hostBuf), "%s", DEVICE_HOSTNAME);
    } else {
        uint64_t mac = ESP.getEfuseMac();
        snprintf(hostBuf, sizeof(hostBuf), "esp32cam-%04X", (uint16_t)(mac >> 32));
    }
    WiFi.setHostname(hostBuf);
    Serial.printf("[SYS] Hostname: %s\n", hostBuf);

#if USE_STATIC_IP
    if (!WiFi.config(STATIC_IP, STATIC_GATEWAY, STATIC_SUBNET, STATIC_DNS1)) {
        Serial.println("[WIFI] Static IP config failed");
    }
#endif

#if FORCE_WPA3_PMF
    WiFi.setMinSecurity(WIFI_AUTH_WPA3_PSK);
    wifi_config_t wifi_cfg = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &wifi_cfg) == ESP_OK) {
        wifi_cfg.sta.pmf_cfg.capable = true;
        wifi_cfg.sta.pmf_cfg.required = true;
        esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    }
#endif

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    unsigned long startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
        esp_task_wdt_reset();
        delay(500);
    }
    if (WiFi.status() == WL_CONNECTED) {
        String ipStr = WiFi.localIP().toString();
        Serial.printf("[WIFI] Connected! IP: %s | HTTP: http://%s/ | Stream: http://%s:%d/\n",
                      ipStr.c_str(), ipStr.c_str(), ipStr.c_str(), STREAM_PORT);
        triggerNtpSync(true);
    } else {
        Serial.println("[WIFI] Offline at boot -> recording to SD with estimate time");
    }

    // Persist state after NTP attempt, capturing boot reason
    if (sdReady) {
        writeTimeState("power_on");
    }

    httpServer.on("/",         HTTP_GET, handleHttpRoot);
    httpServer.on("/jpg",      HTTP_GET, handleHttpJpg);
    httpServer.on("/trigger",  HTTP_GET, handleHttpTrigger);
    httpServer.on("/status",   HTTP_GET, handleHttpStatus);
    httpServer.on("/eject",    HTTP_GET, handleHttpEject);      // ← add here
    httpServer.on("/remount",  HTTP_GET, handleHttpRemount);    // ← add here
    httpServer.begin();
    streamServer.begin();

    xTaskCreatePinnedToCore(cameraCaptureTask, "CamCapture", 8192,  NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(streamPushTask,    "StreamPush", 8192,  NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(sdWriterTask,      "SDWriter",   10240, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(sdMonitorTask, "SDMonitor", 4096, NULL, 1, NULL, 0);
}

// ==========================================
// 14. LOOP
// ==========================================
void loop() {
    esp_task_wdt_reset();
    httpServer.handleClient();

    uint64_t uptimeMs = (uint64_t)(esp_timer_get_time() / 1000ULL);

    // Scheduled reboot - persist state synchronously first
    if (uptimeMs >= scheduledRebootMs) {
        Serial.println("[SYS] 14-day scheduled maintenance reboot");
        persistBeforeReboot("scheduled");
        delay(200);
        ESP.restart();
    }

    // WiFi reconnect watchdog
    if (millis() - lastWifiCheckMs > 15000) {
        lastWifiCheckMs = millis();
        if (WiFi.status() != WL_CONNECTED) {
            Serial.println("[WIFI] Reconnecting...");
            WiFi.disconnect();
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
    }

    // NTP retry while unsynced (every 60 s)
    if (!ntpSynced && WiFi.status() == WL_CONNECTED &&
        (millis() - lastNtpRetryMs > 60000)) {
        lastNtpRetryMs = millis();
        triggerNtpSync(false);
        markNtpSuccessFromBackground();
    }

    // Periodic NTP refresh while synced (every hour)
    if (ntpSynced && WiFi.status() == WL_CONNECTED &&
        (millis() - lastNtpRefreshMs > NTP_REFRESH_INTERVAL_MS)) {
        lastNtpRefreshMs = millis();
        triggerNtpSync(false);
    }

    // Periodic time-state checkpoint deffered if jpeg write is queued
    unsigned long nowMs = millis();
    if (sdReady && !sdSnapPending &&
        (nowMs - lastStateWriteMs > STATE_MIN_INTERVAL_MS)) {
        lastStateWriteMs = nowMs;
        writeTimeState(ntpSynced ? "ntp_active" : "ntp_unavailable");
    }

    vTaskDelay(pdMS_TO_TICKS(50));
}
