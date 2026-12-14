// BIPOD_ACTIVITY_LIMITS_AUDIO_THRESHOLD_V1
// BIPOD_PATCHSET_FRAME_FORENSICS_STORAGE_V1
/*
  ============================================================
  BIPOD-CAM
  ESP32 Camera Streaming and Timelapse Firmware with Tamper Response
  ============================================================

  Boards:
    - AI-Thinker ESP32-CAM
    - Seeed XIAO ESP32-S3 Sense

  Features:
    * Multi-client MJPEG streaming (up to 6 clients)
    * Timelapse to SD card at fixed interval
    * Snapshot on loud noise or sufficient image change %.
    * Hot-swap SD support (safe eject via web)
    * Wi-Fi credentials editable via web
    * Camera orientation (hmirror/vflip) editable via web, persisted to NVS
    * Dead man's switch: after 3 days offline (tracked via wall clock
      and/or reset-to-zero offline counter) + clean power cycle,
      credentials are wiped and the device enters silent
      evidence-recording mode.
    * Persistent time state + reboot history log (survives reboot via SD)
    * On-device SHA-256 capture-provenance sidecar per snapshot - not quite working
    * Always-on noise-triggered snapshot (mic -> RMS -> SD, up to 12/day)
    * Watchdog supervision on all critical tasks

  Change BOARD_* macro below to compile for the other board.
  ============================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <algorithm>
#include <vector>
#include <math.h>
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
#include "mbedtls/md.h"
#include "esp_mac.h"
#include "img_converters.h"

// ==========================================
// BOARD SELECTION — change this line
// ==========================================
#define BOARD_AI_THINKER
//#define BOARD_XIAO_ESP32S3_SENSE

// ==========================================
// 1. WIFI, IDENTITY & NETWORK
// ==========================================
const char* FACTORY_SSID1 = "ssid1";
const char* FACTORY_PASS1 = "pass1";

const char* FACTORY_SSID2 = "Starlink";
const char* FACTORY_PASS2 = "password2";

// Note:
// These factory credentials are compiled into the firmware image.
// They are only used during first-boot provisioning and are copied
// into NVS. After tamper wipe the firmware will not recreate them.

const char* DEVICE_HOSTNAME = "";   // "" = auto "esp32cam-XXXX" from MAC

#define USE_STATIC_IP       false
IPAddress STATIC_IP         (192, 168, 30, 101);
IPAddress STATIC_GATEWAY    (192, 168, 30, 1);
IPAddress STATIC_SUBNET     (255, 255, 255, 0);
IPAddress STATIC_DNS1       (192, 168, 30, 1);

#define FORCE_WPA3_PMF      true

// ==========================================
// 2. NTP & TIMEZONE
// ==========================================
const char* NTP_PRIMARY     = "192.168.30.1";
const char* NTP_SECONDARY   = "nz.pool.ntp.org";
const char* TZ_INFO         = "NZST-12NZDT-13,M9.5.0/2,M4.1.0/3";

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

// Camera defaults
#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE           FRAMESIZE_HD
#endif
#ifndef CAM_JPEG_QUALITY
#define CAM_JPEG_QUALITY        12
#endif

// Timelapse interval
#ifndef FALLBACK_INTERVAL_S
#define FALLBACK_INTERVAL_S     20
#endif
#define FALLBACK_INTERVAL_MS    (FALLBACK_INTERVAL_S * 1000UL)

// ==========================================
// 4. JPEG SAFETY LIMITS
// ==========================================
#define MAX_JPEG_BYTES           (512UL * 1024UL)
#define MIN_VALID_JPEG_BYTES     512
#define JPEG_BUFFER_CAPACITY     (512UL * 1024UL)

// Optional forensic enrichment. Set to 0 to bypass hashing/XMP generation.
// JPEG capture and storage continue when this is disabled or enrichment fails.
#ifndef BIPOD_FORENSICS_ENABLED
#define BIPOD_FORENSICS_ENABLED 1
#endif

// ==========================================
// ACTIVITY CAPTURE SETTINGS
// ==========================================
// These limits are deliberately grouped here so users can adjust them easily.
// Audio currently counts queued captures in a rolling 24-hour RAM window;
// the counter is not yet calendar-day/NVS persistent.
#define AUDIO_MAX_EVENTS_PER_DAY       12
#define VISUAL_MAX_EVENTS_PER_DAY      12  // Reserved for optional visual activity mode

// Audio RMS is calculated from one microphone buffer per measurement.
// Samples have already been multiplied by AUDIO_GAIN before RMS is calculated.
// 4000 is a cautious starting threshold; inspect logged RMS values to tune it.
#define AUDIO_RMS_THRESHOLD             3000.0f
#define AUDIO_TRIGGER_COOLDOWN_MS       60000UL

// Visual activity remains disabled until its detector is implemented.
#define VISUAL_ACTIVITY_ENABLED           1
#define VISUAL_SCAN_LOW_POWER             0
#define VISUAL_SCAN_INTERVAL_MS           2000UL
#define VISUAL_SCAN_LOW_POWER_INTERVAL_MS 5000UL
#define VISUAL_CHANGE_PIXEL_THRESHOLD     28
#define VISUAL_CHANGE_PERCENT_THRESHOLD   8
#define VISUAL_CHANGE_COOLDOWN_MS         180000UL

// ==========================================
// VISUAL ACTIVITY DETECTION
// ==========================================

#ifndef VISUAL_CONFIRM_SCANS
#define VISUAL_CONFIRM_SCANS             1
#endif

// Maximum JPEG size copied for visual analysis.
// Oversized frames are skipped safely.
#ifndef VISUAL_MAX_JPEG_BYTES
#define VISUAL_MAX_JPEG_BYTES            (512UL * 1024UL)
#endif

// Maximum combined analysis-buffer allocation:
// RGB565 + two grayscale buffers.
#ifndef VISUAL_MAX_ANALYSIS_BYTES
#define VISUAL_MAX_ANALYSIS_BYTES        (256UL * 1024UL)
#endif

// Rolling event accounting window.
#ifndef VISUAL_DAILY_WINDOW_MS
#define VISUAL_DAILY_WINDOW_MS           86400000UL
#endif

// Local illumination compensation grid.
#ifndef VISUAL_GRID_COLUMNS
#define VISUAL_GRID_COLUMNS              8
#endif

#ifndef VISUAL_GRID_ROWS
#define VISUAL_GRID_ROWS                 8
#endif

// Gradual baseline adaptation when no activity is detected.
// Higher values adapt more slowly.
#ifndef VISUAL_BASELINE_DIVISOR
#define VISUAL_BASELINE_DIVISOR          16
#endif



// ==========================================
// 5a. ESP32 CAPTURE-PROVENANCE XMP
// ==========================================
#define CAPTURE_XMP_NS_URI       "https://github.com/baboeska/bipod-ov/ns/capture/1.0/"
#define CAPTURE_FIRMWARE_VERSION "4.25-capture"

// ==========================================
// 5. DEAD MAN'S SWITCH CONFIGURATION
// ==========================================
//
// After this many seconds offline, followed by a clean power
// cycle, the device wipes Wi-Fi credentials and enters stolen
// mode. Adjust per deployment.
//
// DRY_RUN_WIPE=1 logs what WOULD happen without actually wiping.
// Test with DRY_RUN_WIPE=1 first. Set to 0 for production.
#define OFFLINE_WIPE_THRESHOLD_S    (3UL * 24UL * 3600UL)
#define DRY_RUN_WIPE                1

// NVS namespace and keys for credentials + tamper state.
// Two Wi-Fi profiles are stored: primary and secondary. The
// device tries primary first, then secondary on failure.
// Both SSIDs are readable via the web interface.
// NEITHER password is ever returned by GET — only accepted by POST.
#define TAMPER_NVS_NAMESPACE          "bipodcfg"
#define TAMPER_NVS_KEY_SSID1          "ssid1"
#define TAMPER_NVS_KEY_PASS1          "pass1"
#define TAMPER_NVS_KEY_SSID2          "ssid2"
#define TAMPER_NVS_KEY_PASS2          "pass2"
#define TAMPER_NVS_KEY_LAST_WIFI_OK   "last_wifi_ok"
#define TAMPER_NVS_KEY_OFFLINE_SECS   "offline_secs"
#define TAMPER_NVS_KEY_TAMPERED       "tampered"
#define TAMPER_NVS_KEY_BOOT_CTR       "boot_ctr"
#define TAMPER_NVS_KEY_FACTORY_SEEDED "factory_seeded"
#define TAMPER_NVS_KEY_HMIRROR        "hmirror"
#define TAMPER_NVS_KEY_VFLIP          "vflip"

// Serial warning shown when entering stolen mode
static const char* STOLEN_DEVICE_WARNING =
    "\n"
    "================================================================\n"
    "  THIS DEVICE HAS BEEN MARKED AS STOLEN.\n"
    "  Wi-Fi credentials have been erased as a tamper response.\n"
    "  The device is recording to SD. Please report to Police.\n"
    "================================================================\n";

// ==========================================
// 6. BOARD HARDWARE DEFINITIONS
// ==========================================
#if !defined(BOARD_AI_THINKER) && !defined(BOARD_XIAO_ESP32S3_SENSE)
  #error "Define BOARD_AI_THINKER or BOARD_XIAO_ESP32S3_SENSE at top of file"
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
  #define HAS_ONBOARD_MIC    1
  #define AUDIO_PORT         82
  #define AUDIO_MAX_CLIENTS  MAX_CLIENTS
  #define MIC_CLK_PIN        42
  #define MIC_DATA_PIN       41
  #define AUDIO_SAMPLE_RATE  16000
  #define AUDIO_CHUNK_BYTES  1024
  #define AUDIO_GAIN         3
#endif



// ==========================================
// 7. PERSISTENT TIME STATE & REBOOT LOG
// ==========================================
#define STATE_FILE                 "/bipod-state.txt"
#define REBOOT_LOG_FILE            "/reboot-history.log"
#define REBOOT_LOG_ARCHIVE_FILE    "/reboot-history.1.log"
#define REBOOT_LOG_MAX_BYTES       (256UL * 1024UL)
#define REBOOT_LOG_TAIL_LINES      50
#define REBOOT_LOG_TAIL_WINDOW_B   12288UL
#define REBOOT_OVERHEAD_S          3
#define STATE_MIN_INTERVAL_S       60
#define STATE_MIN_INTERVAL_MS      (STATE_MIN_INTERVAL_S * 1000UL)
#define STATE_FORCE_STALE_MS       (5UL * 60UL * 1000UL)

#if defined(HAS_ONBOARD_MIC)
  #include "ESP_I2S.h"
#endif



#if defined(HAS_ONBOARD_MIC)
// Internal compatibility aliases used by the existing audio trigger code.
#define NOISE_RMS_THRESHOLD          AUDIO_RMS_THRESHOLD
#define NOISE_TRIGGER_COOLDOWN_MS    AUDIO_TRIGGER_COOLDOWN_MS
#define NOISE_MAX_DAILY_TRIGGERS     AUDIO_MAX_EVENTS_PER_DAY
#define NOISE_DAILY_WINDOW_MS        86400000UL
#endif

#if defined(HAS_ONBOARD_MIC)
volatile float g_lastAudioRms = 0.0f;
volatile uint32_t g_noiseTriggerCount = 0;
static unsigned long s_lastNoiseTriggerMs = 0;
static unsigned long s_noiseWindowStartMs = 0;
static uint32_t s_noiseWindowTriggers = 0;
#endif

struct TimeState {
    time_t   last_epoch            = 0;
    time_t   sync_epoch            = 0;
    uint32_t reboots_since_sync    = 0;
    uint32_t total_boots           = 0;
    char     last_boot_reason[24]  = "unknown";
};

static TimeState         g_state;
static SemaphoreHandle_t stateMutex = NULL;
static unsigned long     lastStateWriteMs = 0;
static volatile bool     g_pendingStateSave = false;

// ==========================================
// 8. GLOBALS
// ==========================================


enum SnapshotSource : uint8_t {
    SNAP_SOURCE_AUDIO,
    SNAP_SOURCE_VISUAL,
    SNAP_SOURCE_TIMELAPSE,
    SNAP_SOURCE_MANUAL
};

static char snapshotSourceCode(SnapshotSource source) {
    switch (source) {
        case SNAP_SOURCE_AUDIO:     return 'A';
        case SNAP_SOURCE_VISUAL:    return 'V';
        case SNAP_SOURCE_TIMELAPSE: return 'T';
        case SNAP_SOURCE_MANUAL:    return 'M';
        default:                    return 'T';
    }
}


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

volatile SnapshotSource sdSnapSource = SNAP_SOURCE_TIMELAPSE;
volatile bool sdSnapPending = false;

volatile bool sdReady   = false;
volatile bool sdEjected = false;
volatile uint64_t g_sdTotalBytes = 0;
volatile uint64_t g_sdUsedBytes  = 0;

// NVS + tamper state
static Preferences       g_nvs;
static SemaphoreHandle_t nvsMutex     = NULL;
static bool              g_nvsReady   = false;
static volatile bool     g_stolenMode = false;

// Set to true once checkTamperWipe() has been evaluated with NTP
static volatile bool     g_tamperNtpEvaluated = false;

// Reset-to-zero offline counter (persisted across reboots in NVS)
static uint64_t          g_persistedOfflineSecs = 0;
static uint64_t          g_offlineAccumMs       = 0;
static uint64_t          g_lastOfflineTickMs    = 0;

bool     ntpSynced = false;
bool     ntpSuccessSinceBoot = false;
volatile bool g_wifiOnline = false;
uint32_t bootFolderId = 0;
uint32_t snapCount = 0;
uint32_t totalSavedSnaps = 0;
uint64_t scheduledRebootMs = REBOOT_INTERVAL_MS;
unsigned long lastTimelapseQueueMs = 0;
unsigned long lastWifiCheckMs = 0;
unsigned long lastNtpRetryMs = 0;
unsigned long lastNtpRefreshMs = 0;

char lastUsedFolder[40] = "";

static const char* STREAM_HEADER =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
  "Access-Control-Allow-Origin: *\r\n\r\n";

static const char* FRAME_HEADER =
  "--frame\r\n"
  "Content-Type: image/jpeg\r\n"
  "Content-Length: %u\r\n\r\n";

#if defined(HAS_ONBOARD_MIC)
I2SClass I2S;
WiFiServer audioServer(AUDIO_PORT);
WiFiClient audioClients[AUDIO_MAX_CLIENTS];

static const uint8_t WAV_HEADER[44] = {
    'R','I','F','F',  0xFF,0xFF,0xFF,0x7F,
    'W','A','V','E',
    'f','m','t',' ',  16,0,0,0,
    1,0,
    1,0,
    0x80,0x3E,0,0,
    0x00,0x7D,0,0,
    2,0,
    16,0,
    'd','a','t','a',  0xFF,0xFF,0xFF,0x7F
};

static const char* AUDIO_HTTP_HEADER =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: audio/wav\r\n"
    "Cache-Control: no-store, no-cache\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Connection: close\r\n\r\n";
#endif




// ==========================================
// 9. FORWARD DECLARATIONS
// ==========================================
void handleHttpOrientation();

bool tryRemountSD();
bool readTimeState();
bool writeTimeState(const char* boot_reason);
void persistBeforeReboot(const char* reason);
static void appendRebootLog(const char* hw_reason, const char* prev_self_reason);
static String readRebootLogTail(size_t maxLines);
bool initNVS();
void updateOfflineTracker(bool connected);
uint64_t getCurrentOfflineSecs();
void persistOfflineSecsToNVS();
void recordWiFiSuccess();
bool checkTamperWipe(bool hasTrustedNtpClock);
void enterStolenMode();
void refreshSdSpaceCache();
uint64_t getCachedFreeMB();
void enforceRingBuffer();
void writeSnapshotToSD(const uint8_t* buf,
                       size_t len,
                       SnapshotSource source);
bool initSD();
bool initCamera();
bool isValidJpeg(const uint8_t* buf, size_t len);
void triggerNtpSync(bool waitBriefly);
void markNtpSuccessFromBackground();
void cameraCaptureTask(void* pvParameters);
void streamPushTask(void* pvParameters);
void sdWriterTask(void* pvParameters);
void sdMonitorTask(void* pvParameters);
static bool loadStoredWiFiProfiles(char* ssid1, size_t ssid1_len,
                                   char* pass1, size_t pass1_len,
                                   char* ssid2, size_t ssid2_len,
                                   char* pass2, size_t pass2_len);
static bool saveStoredWiFiProfiles(const char* ssid1, const char* pass1,
                                   const char* ssid2, const char* pass2);

static bool compute_jpeg_sha256_hex(const uint8_t* buf, size_t len,
                                    char* out_hex, size_t out_hex_cap);
static int build_capture_xmp_segment(uint8_t* out, size_t out_cap,
                                     const char* jpeg_sha256);
static void applyPersistedOrientation();

// ==========================================
// 10. SD SPACE CACHE
// ==========================================
void refreshSdSpaceCache() {
    g_sdTotalBytes = SD_FS.totalBytes();
    g_sdUsedBytes  = SD_FS.usedBytes();
}

uint64_t getCachedFreeMB() {
    uint64_t tot = g_sdTotalBytes;
    uint64_t usd = g_sdUsedBytes;
    return (tot > usd) ? ((tot - usd) / (1024ULL * 1024ULL)) : 0;
}

// ==========================================
// 11. TIME STATE PERSISTENCE & REBOOT LOG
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
    if (!sdReady || sdEjected || !sdMutex || !stateMutex) return false;
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    if (!sdReady || sdEjected) { xSemaphoreGive(sdMutex); return false; }
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        xSemaphoreGive(sdMutex);
        return false;
    }

    time_t now_epoch = 0;
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        now_epoch = mktime(&timeinfo);
    }
    if (now_epoch == 0 && g_state.last_epoch > 0) {
        now_epoch = g_state.last_epoch + REBOOT_OVERHEAD_S;
    }

    char iso[24] = "?";
    if (now_epoch > 0) {
        struct tm tmv;
        localtime_r(&now_epoch, &tmv);
        strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%S", &tmv);
    }

    uint64_t offSecs = getCurrentOfflineSecs();

    char buf[420];
    int n = snprintf(buf, sizeof(buf),
        "last_epoch=%lld\n"
        "last_iso=%s\n"
        "sync_epoch=%lld\n"
        "reboots_since_sync=%lu\n"
        "total_boots=%lu\n"
        "offline_secs=%llu\n"
        "last_boot_reason=%s\n"
        "last_folder=%s\n",
        (long long)now_epoch, iso,
        (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        (unsigned long)g_state.total_boots,
        (unsigned long long)offSecs,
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
    if (ok) g_state.last_epoch = now_epoch;
    xSemaphoreGive(stateMutex);
    xSemaphoreGive(sdMutex);
    return ok;
}

void persistBeforeReboot(const char* reason) {
    updateOfflineTracker(WiFi.status() == WL_CONNECTED);
    persistOfflineSecsToNVS();
    if (sdReady) writeTimeState(reason);
}

static void appendRebootLog(const char* hw_reason, const char* prev_self_reason) {
    if (!sdReady || sdEjected || !sdMutex) return;
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE) return;
    if (!sdReady || sdEjected) {
        xSemaphoreGive(sdMutex);
        return;
    }

    if (SD_FS.exists(REBOOT_LOG_FILE)) {
        File chk = SD_FS.open(REBOOT_LOG_FILE, FILE_READ);
        if (chk) {
            size_t sz = chk.size();
            chk.close();
            if (sz >= REBOOT_LOG_MAX_BYTES) {
                SD_FS.remove(REBOOT_LOG_ARCHIVE_FILE);
                SD_FS.rename(REBOOT_LOG_FILE, REBOOT_LOG_ARCHIVE_FILE);
            }
        }
    }

    char ts[24] = "unsynced";
    struct tm tmv;
    if (getLocalTime(&tmv, 5) && tmv.tm_year > (2024 - 1900)) {
        strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%S", &tmv);
    }

    char line[256];
    int n = snprintf(
        line, sizeof(line),
        "ts=%s boot=%lu hw_reset=%s prev_reason=%s last_epoch=%lld offline_secs=%llu stolen=%d\n",
        ts,
        (unsigned long)g_state.total_boots,
        hw_reason ? hw_reason : "unknown",
        (prev_self_reason && prev_self_reason[0]) ? prev_self_reason : "none",
        (long long)g_state.last_epoch,
        (unsigned long long)getCurrentOfflineSecs(),
        g_stolenMode ? 1 : 0
    );

    File f = SD_FS.open(REBOOT_LOG_FILE, FILE_APPEND);
    if (f && n > 0) {
        f.write((const uint8_t*)line, (size_t)n);
        f.close();
    }

    xSemaphoreGive(sdMutex);
}

static String readRebootLogTail(size_t maxLines) {
    if (!sdReady || sdEjected || !sdMutex) {
        return "SD card not ready or ejected.\n";
    }
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return "SD busy, try again.\n";
    }
    if (!sdReady || sdEjected || !SD_FS.exists(REBOOT_LOG_FILE)) {
        xSemaphoreGive(sdMutex);
        return "No reboot log found yet.\n";
    }

    File f = SD_FS.open(REBOOT_LOG_FILE, FILE_READ);
    if (!f) {
        xSemaphoreGive(sdMutex);
        return "Failed to open reboot log.\n";
    }

    size_t fileSize = f.size();
    if (fileSize > REBOOT_LOG_TAIL_WINDOW_B) {
        f.seek(fileSize - REBOOT_LOG_TAIL_WINDOW_B);
        while (f.available()) {
            if (f.read() == '\n') break;
        }
    }

    std::vector<String> lines;
    lines.reserve(maxLines + 4);
    String cur;
    while (f.available()) {
        char c = (char)f.read();
        if (c == '\n') {
            if (cur.length() > 0) {
                lines.push_back(cur);
                if (lines.size() > maxLines) {
                    lines.erase(lines.begin());
                }
                cur = "";
            }
        } else if (c != '\r' && cur.length() < 300) {
            cur += c;
        }
    }
    if (cur.length() > 0) {
        lines.push_back(cur);
        if (lines.size() > maxLines) {
            lines.erase(lines.begin());
        }
    }
    f.close();
    xSemaphoreGive(sdMutex);

    String out;
    out.reserve(lines.size() * 110);
    for (const auto& l : lines) {
        out += l;
        out += '\n';
    }
    return (out.length() > 0) ? out : "(empty log)\n";
}

// ==========================================
// 12. NVS CREDENTIAL & OFFLINE COUNTER MANAGEMENT
// ==========================================
bool initNVS() {
    if (g_nvsReady) return true;
    if (!g_nvs.begin(TAMPER_NVS_NAMESPACE, false)) {
        Serial.println("[NVS] Failed to open namespace");
        return false;
    }
    g_nvsReady = true;
    return true;
}

void updateOfflineTracker(bool connected) {
    uint64_t nowMs = (uint64_t)(esp_timer_get_time() / 1000ULL);
    if (g_lastOfflineTickMs == 0) {
        g_lastOfflineTickMs = nowMs;
    }

    if (connected) {
        if (g_persistedOfflineSecs != 0 || g_offlineAccumMs != 0) {
            g_persistedOfflineSecs = 0;
            g_offlineAccumMs = 0;
            persistOfflineSecsToNVS();
            Serial.println("[BOMB] Wi-Fi connected — offline counter reset to 0");
        }
        g_lastOfflineTickMs = nowMs;
    } else {
        if (nowMs >= g_lastOfflineTickMs) {
            g_offlineAccumMs += (nowMs - g_lastOfflineTickMs);
        }
        g_lastOfflineTickMs = nowMs;
    }
}

uint64_t getCurrentOfflineSecs() {
    return g_persistedOfflineSecs + (g_offlineAccumMs / 1000ULL);
}

void persistOfflineSecsToNVS() {
    if (!initNVS()) return;
    if (nvsMutex && xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;

    uint64_t totalOffline = getCurrentOfflineSecs();
    uint64_t stored = g_nvs.getULong64(TAMPER_NVS_KEY_OFFLINE_SECS, 0);
    if (stored != totalOffline) {
        g_nvs.putULong64(TAMPER_NVS_KEY_OFFLINE_SECS, totalOffline);
    }

    if (nvsMutex) xSemaphoreGive(nvsMutex);
}

// ==========================================
// 12a. REBOOT REASON DIAGNOSTICS
// ==========================================
static const char* resetReasonString(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_UNKNOWN:   return "unknown";
        case ESP_RST_POWERON:   return "power_on";
        case ESP_RST_EXT:       return "external_pin";
        case ESP_RST_SW:        return "software_restart";
        case ESP_RST_PANIC:     return "panic_crash";
        case ESP_RST_INT_WDT:   return "interrupt_wdt";
        case ESP_RST_TASK_WDT:  return "task_wdt";
        case ESP_RST_WDT:       return "other_wdt";
        case ESP_RST_DEEPSLEEP: return "deep_sleep_wake";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_SDIO:      return "sdio";
        default:                return "unrecognized";
    }
}

static void logBootReason() {
    esp_reset_reason_t r = esp_reset_reason();
    const char* reason = resetReasonString(r);

    const char* category;
    switch (r) {
        case ESP_RST_POWERON:
        case ESP_RST_DEEPSLEEP:
            category = "expected (power cycle)";
            break;
        case ESP_RST_SW:
            category = "expected (software restart)";
            break;
        case ESP_RST_BROWNOUT:
            category = "WARNING (brownout - check power supply)";
            break;
        case ESP_RST_PANIC:
            category = "ERROR (firmware crash)";
            break;
        case ESP_RST_TASK_WDT:
        case ESP_RST_INT_WDT:
        case ESP_RST_WDT:
            category = "ERROR (watchdog reset - task hung)";
            break;
        default:
            category = "unknown";
            break;
    }

    Serial.println("----------------------------------------");
    Serial.printf("[BOOT] Reset reason: %s (%s)\n", reason, category);
    Serial.printf("[BOOT] Boot #%lu | Offline counter: %llus\n",
                  (unsigned long)g_state.total_boots,
                  (unsigned long long)getCurrentOfflineSecs());
    if (g_state.last_boot_reason[0] != '\0') {
        Serial.printf("[BOOT] Previous boot reason (self-recorded): %s\n",
                      g_state.last_boot_reason);
    }
    Serial.println("----------------------------------------");
}

static bool loadStoredWiFiProfiles(char* ssid1, size_t ssid1_len,
                                   char* pass1, size_t pass1_len,
                                   char* ssid2, size_t ssid2_len,
                                   char* pass2, size_t pass2_len) {
    if (!initNVS()) return false;
    if (nvsMutex && xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;

    String s1 = g_nvs.getString(TAMPER_NVS_KEY_SSID1, "");
    String p1 = g_nvs.getString(TAMPER_NVS_KEY_PASS1, "");
    String s2 = g_nvs.getString(TAMPER_NVS_KEY_SSID2, "");
    String p2 = g_nvs.getString(TAMPER_NVS_KEY_PASS2, "");

    if (nvsMutex) xSemaphoreGive(nvsMutex);

    if (s1.length() > 0 && s1.length() < ssid1_len) {
        strncpy(ssid1, s1.c_str(), ssid1_len - 1);
        ssid1[ssid1_len - 1] = '\0';
    } else {
        ssid1[0] = '\0';
    }
    if (p1.length() < pass1_len) {
        strncpy(pass1, p1.c_str(), pass1_len - 1);
        pass1[pass1_len - 1] = '\0';
    } else {
        pass1[0] = '\0';
    }
    if (s2.length() > 0 && s2.length() < ssid2_len) {
        strncpy(ssid2, s2.c_str(), ssid2_len - 1);
        ssid2[ssid2_len - 1] = '\0';
    } else {
        ssid2[0] = '\0';
    }
    if (p2.length() < pass2_len) {
        strncpy(pass2, p2.c_str(), pass2_len - 1);
        pass2[pass2_len - 1] = '\0';
    } else {
        pass2[0] = '\0';
    }

    return (ssid1[0] != '\0' || ssid2[0] != '\0');
}

static bool saveStoredWiFiProfiles(const char* ssid1, const char* pass1,
                                   const char* ssid2, const char* pass2) {
    if (!initNVS()) return false;
    if (nvsMutex && xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(200)) != pdTRUE) return false;

    bool ok = false;

    if (ssid1 && ssid1[0]) {
        if (g_nvs.putString(TAMPER_NVS_KEY_SSID1, ssid1) > 0 &&
            g_nvs.putString(TAMPER_NVS_KEY_PASS1, pass1 ? pass1 : "") >= 0) {
            ok = true;
            Serial.printf("[NVS] Saved primary Wi-Fi (SSID=\"%s\")\n", ssid1);
        }
    } else {
        g_nvs.remove(TAMPER_NVS_KEY_SSID1);
        g_nvs.remove(TAMPER_NVS_KEY_PASS1);
        Serial.println("[NVS] Cleared primary Wi-Fi profile");
    }

    if (ssid2 && ssid2[0]) {
        if (g_nvs.putString(TAMPER_NVS_KEY_SSID2, ssid2) > 0 &&
            g_nvs.putString(TAMPER_NVS_KEY_PASS2, pass2 ? pass2 : "") >= 0) {
            ok = true;
            Serial.printf("[NVS] Saved secondary Wi-Fi (SSID=\"%s\")\n", ssid2);
        }
    } else {
        g_nvs.remove(TAMPER_NVS_KEY_SSID2);
        g_nvs.remove(TAMPER_NVS_KEY_PASS2);
        Serial.println("[NVS] Cleared secondary Wi-Fi profile");
    }

    if (nvsMutex) xSemaphoreGive(nvsMutex);
    return ok;
}

// Reject anything before 2025-01-01 so a garbage or SD-seeded clock
// can't be mistaken for a real "success" timestamp.
#define EPOCH_SANITY_MIN 1735689600LL

void recordWiFiSuccess() {
    if (!initNVS()) return;
    updateOfflineTracker(true);

    time_t now = time(nullptr);
    if ((int64_t)now < EPOCH_SANITY_MIN) return;

    if (nvsMutex && xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    g_nvs.putULong64(TAMPER_NVS_KEY_LAST_WIFI_OK, (uint64_t)now);
    if (nvsMutex) xSemaphoreGive(nvsMutex);
}

// ==========================================
// 13. DEAD MAN'S SWITCH
// ==========================================
bool checkTamperWipe(bool hasTrustedNtpClock) {
    if (!initNVS()) {
        Serial.println("[BOMB] NVS unavailable, cannot evaluate tamper");
        return false;
    }
    if (g_nvs.getBool(TAMPER_NVS_KEY_TAMPERED, false)) {
        Serial.println("[BOMB] Device previously marked stolen — remaining in stolen mode");
        return true;
    }

    uint64_t offline_counter_secs = getCurrentOfflineSecs();
    uint64_t last_ok_epoch        = g_nvs.getULong64(TAMPER_NVS_KEY_LAST_WIFI_OK, 0);
    uint64_t wall_offline_secs    = 0;

    if (last_ok_epoch >= (uint64_t)EPOCH_SANITY_MIN) {
        time_t now = time(nullptr);
        if (!hasTrustedNtpClock && (int64_t)now < EPOCH_SANITY_MIN) {
            if (g_state.last_epoch >= (time_t)EPOCH_SANITY_MIN) {
                now = g_state.last_epoch + REBOOT_OVERHEAD_S;
            }
        }
        if ((int64_t)now >= EPOCH_SANITY_MIN && (uint64_t)now > last_ok_epoch) {
            wall_offline_secs = (uint64_t)now - last_ok_epoch;
        }
    }

    uint64_t effective_offline_secs = std::max(offline_counter_secs, wall_offline_secs);

    esp_reset_reason_t reason = esp_reset_reason();
    bool clean_power_cycle = (reason == ESP_RST_POWERON || reason == ESP_RST_DEEPSLEEP);

    Serial.printf("[BOMB] Tamper check: counter=%llus wall=%llus effective=%llus "
                  "threshold=%lus boot_reason=%d clean=%s\n",
                  (unsigned long long)offline_counter_secs,
                  (unsigned long long)wall_offline_secs,
                  (unsigned long long)effective_offline_secs,
                  (unsigned long)OFFLINE_WIPE_THRESHOLD_S,
                  (int)reason, clean_power_cycle ? "yes" : "no");

    if (effective_offline_secs <= OFFLINE_WIPE_THRESHOLD_S) return false;
    if (!clean_power_cycle) {
        Serial.println("[BOMB] Offline threshold exceeded but boot was not a clean "
                       "power cycle. Not wiping.");
        return false;
    }

    Serial.println("[BOMB] *** TAMPER RESPONSE TRIGGERED ***");
    Serial.printf("[BOMB] Offline for %llu seconds (%.1f days)\n",
                  (unsigned long long)effective_offline_secs,
                  effective_offline_secs / 86400.0);

    if (DRY_RUN_WIPE) {
        Serial.println("[BOMB] DRY_RUN_WIPE=1 — would have wiped credentials "
                       "but skipped (set to 0 for production)");
        return false;
    }

    if (nvsMutex && xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        g_nvs.remove(TAMPER_NVS_KEY_SSID1);
        g_nvs.remove(TAMPER_NVS_KEY_PASS1);
        g_nvs.remove(TAMPER_NVS_KEY_SSID2);
        g_nvs.remove(TAMPER_NVS_KEY_PASS2);
        g_nvs.remove(TAMPER_NVS_KEY_LAST_WIFI_OK);
        g_nvs.putBool(TAMPER_NVS_KEY_TAMPERED, true);
        xSemaphoreGive(nvsMutex);
    } else {
        g_nvs.remove(TAMPER_NVS_KEY_SSID1);
        g_nvs.remove(TAMPER_NVS_KEY_PASS1);
        g_nvs.remove(TAMPER_NVS_KEY_SSID2);
        g_nvs.remove(TAMPER_NVS_KEY_PASS2);
        g_nvs.remove(TAMPER_NVS_KEY_LAST_WIFI_OK);
        g_nvs.putBool(TAMPER_NVS_KEY_TAMPERED, true);
    }
    Serial.println("[BOMB] Wi-Fi credentials erased. Tampered flag set.");
    return true;
}

void enterStolenMode() {
    g_stolenMode = true;

    Serial.println(STOLEN_DEVICE_WARNING);
    Serial.printf("[STOLEN] MAC: %s\n", WiFi.macAddress().c_str());
    Serial.printf("[STOLEN] Wi-Fi OFF. No web server. No stream.\n");
    Serial.printf("[STOLEN] Camera + SD timelapse continue silently.\n");

#if defined(BOARD_AI_THINKER)
    pinMode(4, OUTPUT);
    for (int i = 0; i < 3; i++) {
        digitalWrite(4, HIGH); delay(300);
        digitalWrite(4, LOW);  delay(300);
    }
#elif defined(BOARD_XIAO_ESP32S3_SENSE) && defined(LED_BUILTIN)
    pinMode(LED_BUILTIN, OUTPUT);
    for (int i = 0; i < 3; i++) {
        digitalWrite(LED_BUILTIN, HIGH); delay(300);
        digitalWrite(LED_BUILTIN, LOW);  delay(300);
    }
#endif
}

// ==========================================
// 14. NTP SYNC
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

                // Evaluate tamper BEFORE resetting offline counters on NTP sync
                if (!g_tamperNtpEvaluated) {
                    g_tamperNtpEvaluated = true;
                    if (checkTamperWipe(true)) {
                        enterStolenMode();
                        WiFi.disconnect(true);
                        WiFi.mode(WIFI_OFF);
                        g_wifiOnline = false;
                        return;
                    }
                }

                recordWiFiSuccess();
                g_pendingStateSave = true;

                char timeStr[32];
                strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S %Z", &timeinfo);
                Serial.printf("[NTP] Synced! Local time: %s\n", timeStr);
                return;
            }
        }
        Serial.println("[NTP] Still waiting (will retry in background)");
    }
}

void markNtpSuccessFromBackground() {
    if (WiFi.status() != WL_CONNECTED) return;

    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        if (!ntpSynced) {
            ntpSynced = true;
            ntpSuccessSinceBoot = true;
            g_state.sync_epoch = time(nullptr);
            g_state.reboots_since_sync = 0;
            lastNtpRefreshMs = millis();

            if (!g_tamperNtpEvaluated) {
                g_tamperNtpEvaluated = true;
                if (checkTamperWipe(true)) {
                    enterStolenMode();
                    WiFi.disconnect(true);
                    WiFi.mode(WIFI_OFF);
                    g_wifiOnline = false;
                    return;
                }
            }

            recordWiFiSuccess();
            g_pendingStateSave = true;
            Serial.printf("[NTP] Background sync detected, epoch=%lld\n",
                          (long long)g_state.sync_epoch);
        }
    }
}

// ==========================================
// 15. HTTP HANDLERS
// ==========================================
void handleHttpRoot() {
    String ip = WiFi.localIP().toString();
    String html =
        "<!DOCTYPE html><html><head><title>Bipod-Cam</title>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<style>"
        "body{font-family:sans-serif;background:#111;color:#eee;padding:16px;max-width:800px}"
        "img{max-width:100%;border:1px solid #333;border-radius:6px}"
        "a{color:#58a6ff}"
        "button{background:#222;color:#eee;border:1px solid #555;border-radius:6px;"
        "padding:10px 16px;margin:4px;font-size:16px;cursor:pointer}"
        "button:active{background:#444}"
        "button.danger{background:#522;border-color:#a55}"
        "input{background:#222;color:#eee;border:1px solid #555;border-radius:4px;"
        "padding:8px;margin:4px 0;width:100%;box-sizing:border-box;font-size:14px}"
        "label{display:block;margin-top:12px;color:#aaa;font-size:12px}"
        "fieldset{border:1px solid #333;border-radius:6px;padding:12px;margin:12px 0}"
        "legend{padding:0 8px;color:#58a6ff}"
        "#msg{margin-top:12px;padding:8px;border-radius:4px;display:none}"
        "#msg.ok{background:#252;color:#8f8;display:block}"
        "#msg.err{background:#522;color:#f88;display:block}"
        "</style></head><body>"
        "<h2>Bipod-Cam (" BOARD_NAME ")</h2>"
        "<p><a href='/jpg'>/jpg</a> | "
        "<a href='/trigger'>/trigger</a> | "
        "<a href='/status'>/status</a> | "
        "<a href='/reboots'>/reboots</a> | "
        "<a href='http://" + ip + ":" + String(STREAM_PORT) + "/'>:" + String(STREAM_PORT) + " (MJPEG)</a></p>"

        "<fieldset><legend>SD Card</legend>"
        "<button onclick=\"act('/eject')\">Safe Eject</button>"
        "<button onclick=\"act('/remount')\">Remount</button>"
        "</fieldset>"

        "<fieldset><legend>Camera Orientation</legend>"
        "<label style='display:inline-block;margin-right:16px'>"
        "<input id='hmirror' type='checkbox' style='width:auto;margin-right:6px'>"
        "Mirror horizontally</label>"
        "<label style='display:inline-block'>"
        "<input id='vflip' type='checkbox' style='width:auto;margin-right:6px'>"
        "Flip vertically</label>"
        "<p style='color:#aaa;font-size:12px;margin-top:12px'>"
        "Changes apply immediately, no reboot. Persisted to NVS."
        "</p>"
        "<button onclick=\"saveOrientation()\">Apply</button>"
        "</fieldset>"

        "<fieldset><legend>Wi-Fi Configuration</legend>"
        "<label>Primary SSID</label>"
        "<input id='ssid1' type='text' placeholder='(not configured)'>"
        "<label>Primary Password (leave blank to keep current)</label>"
        "<input id='pass1' type='password' placeholder='(unchanged)'>"
        "<label>Secondary SSID (optional fallback)</label>"
        "<input id='ssid2' type='text' placeholder='(not configured)'>"
        "<label>Secondary Password (leave blank to keep current)</label>"
        "<input id='pass2' type='password' placeholder='(unchanged)'>"
        "<p style='color:#aaa;font-size:12px;margin-top:12px'>"
        "Saving will reboot the device. Existing passwords are not shown — "
        "leave password fields blank to keep them, or enter new ones to replace."
        "</p>"
        "<button class='danger' onclick=\"saveWifi()\">Save and Reboot</button>"
        "</fieldset>"

        "<div id='msg'></div>"
        "<img src='http://" + ip + ":" + String(STREAM_PORT) + "/' alt='Live Stream'/>"

        "<script>"
        "function setMsg(t, ok){"
        "  const m = document.getElementById('msg');"
        "  m.textContent = t; m.className = ok ? 'ok' : 'err';"
        "}"
        "async function act(u){"
        "  setMsg('working...', true);"
        "  try{"
        "    const r = await fetch(u);"
        "    const j = await r.json();"
        "    setMsg(JSON.stringify(j), r.ok);"
        "  }catch(e){ setMsg('error: '+e, false); }"
        "}"
        "async function loadCurrentWifi(){"
        "  try{"
        "    const r = await fetch('/wifi');"
        "    const j = await r.json();"
        "    if(j.primary){"
        "      document.getElementById('ssid1').value = j.primary.ssid || '';"
        "    }"
        "    if(j.secondary){"
        "      document.getElementById('ssid2').value = j.secondary.ssid || '';"
        "    }"
        "  }catch(e){ console.log(e); }"
        "}"
        "async function saveWifi(){"
        "  if(!confirm('Save new Wi-Fi configuration and reboot?')) return;"
        "  const fd = new FormData();"
        "  fd.append('ssid1', document.getElementById('ssid1').value);"
        "  fd.append('pass1', document.getElementById('pass1').value);"
        "  fd.append('ssid2', document.getElementById('ssid2').value);"
        "  fd.append('pass2', document.getElementById('pass2').value);"
        "  setMsg('saving and rebooting...', true);"
        "  try{"
        "    const r = await fetch('/wifi', {method:'POST', body:fd});"
        "    await r.json();"
        "    setMsg('Saved. Rebooting. Reconnect in ~10 seconds.', true);"
        "  }catch(e){"
        "    setMsg('rebooting (connection dropped as expected)', true);"
        "  }"
        "}"
        "async function loadOrientation(){"
        "  try{"
        "    const r = await fetch('/orientation');"
        "    const j = await r.json();"
        "    document.getElementById('hmirror').checked = !!j.hmirror;"
        "    document.getElementById('vflip').checked = !!j.vflip;"
        "  }catch(e){ console.log(e); }"
        "}"
        "async function saveOrientation(){"
        "  const fd = new FormData();"
        "  fd.append('hmirror', document.getElementById('hmirror').checked ? '1' : '0');"
        "  fd.append('vflip', document.getElementById('vflip').checked ? '1' : '0');"
        "  setMsg('applying...', true);"
        "  try{"
        "    const r = await fetch('/orientation', {method:'POST', body:fd});"
        "    const j = await r.json();"
        "    setMsg('Orientation saved: ' + JSON.stringify(j), r.ok);"
        "  }catch(e){ setMsg('error: ' + e, false); }"
        "}"
        "loadCurrentWifi();"
        "loadOrientation();"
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
            if (snapCopy) { memcpy(snapCopy, sharedJpegBuf, sharedJpegLen); snapLen = sharedJpegLen; }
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

void handleHttpReboots() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");
    httpServer.sendHeader("Cache-Control", "no-store");
    String tail = readRebootLogTail(REBOOT_LOG_TAIL_LINES);
    httpServer.send(200, "text/plain; charset=utf-8", tail);
}

void handleHttpStatus() {
    int connectedClients = 0;
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (activeClients[i] && activeClients[i].connected()) connectedClients++;
    }
    uint64_t totalMB = 0, freeMB = 0;
    if (sdReady) {
        totalMB = g_sdTotalBytes / (1024ULL * 1024ULL);
        freeMB  = getCachedFreeMB();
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

    uint64_t lastWifiOk = g_nvsReady
        ? g_nvs.getULong64(TAMPER_NVS_KEY_LAST_WIFI_OK, 0) : 0;
    uint64_t offSecs = getCurrentOfflineSecs();

    char _s1[64] = {0}, _p1[128] = {0};
    char _s2[64] = {0}, _p2[128] = {0};
    loadStoredWiFiProfiles(_s1, sizeof(_s1), _p1, sizeof(_p1),
                           _s2, sizeof(_s2), _p2, sizeof(_p2));

    uint64_t uptimeSec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
    char json[1360];
    snprintf(json, sizeof(json),
        "{"
        "\"board\":\"%s\",\"hostname\":\"%s\",\"ip\":\"%s\","
        "\"stream_port\":%d,\"uptime_sec\":%llu,\"rssi_dbm\":%d,"
        "\"ntp_synced\":%s,\"local_time\":\"%s\",\"current_epoch\":%lld,"
        "\"time_source\":\"%s\",\"last_known_epoch\":%lld,\"sync_epoch\":%lld,"
        "\"reboots_since_sync\":%lu,\"total_boots\":%lu,\"prev_boot_reason\":\"%s\","
        "\"frame_counter\":%lu,\"active_clients\":%d,\"max_clients\":%d,"
        "\"sd_ready\":%s,\"sd_total_mb\":%llu,\"sd_free_mb\":%llu,"
        "\"saved_snapshots\":%lu,\"free_psram_kb\":%u,"
        "\"last_wifi_ok_epoch\":%llu,\"offline_secs\":%llu,\"offline_threshold_hours\":%lu,"
        "\"stolen_mode\":%s,"
        "\"wifi_primary_ssid\":\"%s\",\"wifi_primary_password_set\":%s,"
        "\"wifi_secondary_ssid\":\"%s\",\"wifi_secondary_password_set\":%s"
        "}",
        BOARD_NAME, WiFi.getHostname(), WiFi.localIP().toString().c_str(),
        STREAM_PORT, (unsigned long long)uptimeSec, WiFi.RSSI(),
        ntpSynced ? "true" : "false", timeBuf, (long long)nowEpoch,
        timeSource,
        (long long)g_state.last_epoch, (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        (unsigned long)g_state.total_boots,
        g_state.last_boot_reason,
        (unsigned long)frameCounter, connectedClients, MAX_CLIENTS,
        sdReady ? "true" : "false",
        (unsigned long long)totalMB, (unsigned long long)freeMB,
        (unsigned long)totalSavedSnaps,
        (unsigned)(ESP.getFreePsram() / 1024),
        (unsigned long long)lastWifiOk,
        (unsigned long long)offSecs,
        (unsigned long)(OFFLINE_WIPE_THRESHOLD_S / 3600UL),
        g_stolenMode ? "true" : "false",
        _s1, _p1[0] ? "true" : "false",
        _s2, _p2[0] ? "true" : "false");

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
    sdEjected = true;
    bool drained = false;
    for (int i = 0; i < 20; i++) {
        if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (!sdSnapPending) {
                sdReady = false;
                g_sdTotalBytes = 0; g_sdUsedBytes = 0;
#if defined(BOARD_AI_THINKER)
                SD_MMC.end();
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
                SD.end();
#endif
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
    Serial.println("[SD] Safe eject complete");
    httpServer.send(200, "application/json",
                    "{\"ejected\":true,\"note\":\"card can be removed now\"}");
}

void handleHttpRemount() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");
    sdEjected = false;
    sdReady   = false;
    bool ok = tryRemountSD();
    if (ok) httpServer.send(200, "application/json", "{\"remounted\":true}");
    else    httpServer.send(503, "application/json",
                            "{\"remounted\":false,\"note\":\"no card or mount failed\"}");
}

void handleHttpWifi() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    if (httpServer.method() == HTTP_GET) {
        char ssid1[64] = {0}, pass1[128] = {0};
        char ssid2[64] = {0}, pass2[128] = {0};
        loadStoredWiFiProfiles(ssid1, sizeof(ssid1), pass1, sizeof(pass1),
                               ssid2, sizeof(ssid2), pass2, sizeof(pass2));

        char json[384];
        snprintf(json, sizeof(json),
            "{"
            "\"primary\":{\"ssid\":\"%s\",\"password_set\":%s},"
            "\"secondary\":{\"ssid\":\"%s\",\"password_set\":%s}"
            "}",
            ssid1, pass1[0] ? "true" : "false",
            ssid2, pass2[0] ? "true" : "false");
        httpServer.send(200, "application/json", json);
        return;
    }

    if (httpServer.method() == HTTP_POST) {
        char newSsid1[64] = {0}, newPass1[128] = {0};
        char newSsid2[64] = {0}, newPass2[128] = {0};

        loadStoredWiFiProfiles(newSsid1, sizeof(newSsid1), newPass1, sizeof(newPass1),
                               newSsid2, sizeof(newSsid2), newPass2, sizeof(newPass2));

        bool changed = false;

        if (httpServer.hasArg("ssid1")) {
            String s = httpServer.arg("ssid1");
            s.trim();
            if (s.length() >= sizeof(newSsid1)) {
                httpServer.send(400, "application/json", "{\"error\":\"ssid1 too long\"}");
                return;
            }
            strncpy(newSsid1, s.c_str(), sizeof(newSsid1) - 1);
            newSsid1[sizeof(newSsid1) - 1] = '\0';
            if (newSsid1[0] == '\0') newPass1[0] = '\0';
            changed = true;
        }
        if (httpServer.hasArg("pass1")) {
            String p = httpServer.arg("pass1");
            if (p.length() >= sizeof(newPass1)) {
                httpServer.send(400, "application/json", "{\"error\":\"pass1 too long\"}");
                return;
            }
            if (p.length() > 0) {
                strncpy(newPass1, p.c_str(), sizeof(newPass1) - 1);
                newPass1[sizeof(newPass1) - 1] = '\0';
                changed = true;
            }
        }
        if (httpServer.hasArg("ssid2")) {
            String s = httpServer.arg("ssid2");
            s.trim();
            if (s.length() >= sizeof(newSsid2)) {
                httpServer.send(400, "application/json", "{\"error\":\"ssid2 too long\"}");
                return;
            }
            strncpy(newSsid2, s.c_str(), sizeof(newSsid2) - 1);
            newSsid2[sizeof(newSsid2) - 1] = '\0';
            if (newSsid2[0] == '\0') newPass2[0] = '\0';
            changed = true;
        }
        if (httpServer.hasArg("pass2")) {
            String p = httpServer.arg("pass2");
            if (p.length() >= sizeof(newPass2)) {
                httpServer.send(400, "application/json", "{\"error\":\"pass2 too long\"}");
                return;
            }
            if (p.length() > 0) {
                strncpy(newPass2, p.c_str(), sizeof(newPass2) - 1);
                newPass2[sizeof(newPass2) - 1] = '\0';
                changed = true;
            }
        }

        if (!changed) {
            httpServer.send(400, "application/json", "{\"error\":\"no changes\"}");
            return;
        }

        if (!saveStoredWiFiProfiles(newSsid1, newPass1, newSsid2, newPass2)) {
            httpServer.send(500, "application/json", "{\"error\":\"failed to save\"}");
            return;
        }

        Serial.println("[WIFI] Profiles updated via web, rebooting in 2s");

        httpServer.send(200, "application/json",
                        "{\"saved\":true,\"rebooting\":true}");

        delay(500);
        persistBeforeReboot("wifi_config_changed");
        delay(500);
        ESP.restart();
        return;
    }
    httpServer.send(405, "text/plain", "Method not allowed");
}

void handleHttpOrientation() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    if (httpServer.method() == HTTP_GET) {
        bool hm = g_nvsReady && g_nvs.getBool(TAMPER_NVS_KEY_HMIRROR, false);
        bool vf = g_nvsReady && g_nvs.getBool(TAMPER_NVS_KEY_VFLIP, false);
        char json[96];
        snprintf(json, sizeof(json),
                 "{\"hmirror\":%s,\"vflip\":%s}",
                 hm ? "true" : "false", vf ? "true" : "false");
        httpServer.send(200, "application/json", json);
        return;
    }

    if (httpServer.method() == HTTP_POST) {
        if (!initNVS()) {
            httpServer.send(500, "application/json",
                            "{\"error\":\"NVS unavailable\"}");
            return;
        }
        bool hm = httpServer.hasArg("hmirror") &&
                  httpServer.arg("hmirror") == "1";
        bool vf = httpServer.hasArg("vflip") &&
                  httpServer.arg("vflip") == "1";
        g_nvs.putBool(TAMPER_NVS_KEY_HMIRROR, hm);
        g_nvs.putBool(TAMPER_NVS_KEY_VFLIP, vf);
        applyPersistedOrientation();
        char json[96];
        snprintf(json, sizeof(json),
                 "{\"saved\":true,\"hmirror\":%s,\"vflip\":%s}",
                 hm ? "true" : "false", vf ? "true" : "false");
        httpServer.send(200, "application/json", json);
        Serial.printf("[CAM] Orientation saved: hmirror=%d vflip=%d\n", hm, vf);
        return;
    }

    httpServer.send(405, "text/plain", "Method not allowed");
}

// ==========================================
// 16. SD INIT, RING BUFFER, SNAPSHOT
// ==========================================
bool initSD() {
#if defined(BOARD_AI_THINKER)
    if (!SD_MMC.begin("/sdcard", true)) {
        Serial.println("[SD] AI-Thinker SD_MMC mount failed");
        return false;
    }
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
    SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN, SPI, 40000000)) {
        Serial.println("[SD] XIAO S3 SD mount failed");
        return false;
    }
#endif
    refreshSdSpaceCache();
    Serial.printf("[SD] Mounted. Total: %llu MB, Free: %llu MB\n",
                  (unsigned long long)(g_sdTotalBytes / (1024ULL * 1024ULL)),
                  (unsigned long long)getCachedFreeMB());

    if (!SD_FS.exists("/unsynced")) SD_FS.mkdir("/unsynced");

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

static void collectFoldersIn(const char* parentPath, const char* activeBootFolder,
                              std::vector<String>& out) {
    File parent = SD_FS.open(parentPath);
    if (!parent || !parent.isDirectory()) return;
    String prefix = (strcmp(parentPath, "/") == 0) ? "/" : (String(parentPath) + "/");

    File entry = parent.openNextFile();
    while (entry) {
        if (entry.isDirectory()) {
            String name = String(entry.name());
            if (!name.startsWith("/")) name = prefix + name;
            bool prot = (
                name == "/System Volume Information" ||
                name == "/unsynced" ||
                name == String(activeBootFolder) ||
                name == String(lastUsedFolder)
            );
            if (!prot) out.push_back(name);
        }
        entry.close();
        entry = parent.openNextFile();
    }
    parent.close();
}

void enforceRingBuffer() {
    if (!sdReady) return;
    if (getCachedFreeMB() > MIN_FREE_SPACE_MB) return;

    refreshSdSpaceCache();
    uint64_t freeMB = getCachedFreeMB();
    if (freeMB > MIN_FREE_SPACE_MB) return;

    const uint64_t targetFreeMB = (uint64_t)MIN_FREE_SPACE_MB * 4;
    int safety = 10;

    while (freeMB < targetFreeMB && safety-- > 0) {
        char bootFolder[36];
        snprintf(bootFolder, sizeof(bootFolder), "/unsynced/boot_%05lu",
                 (unsigned long)bootFolderId);

        std::vector<String> candidates;
        collectFoldersIn("/", bootFolder, candidates);
        collectFoldersIn("/unsynced", bootFolder, candidates);
        if (candidates.empty()) {
            Serial.println("[SD] Low space, no deletable folders");
            return;
        }
        std::sort(candidates.begin(), candidates.end());
        String oldestDir = candidates.front();
        Serial.printf("[SD] Purging: %s\n", oldestDir.c_str());

        std::vector<String> toDelete;
        File dir = SD_FS.open(oldestDir);
        if (!dir || !dir.isDirectory()) return;
        File f = dir.openNextFile();
        while (f) {
            String fname = String(f.name());
            String fPath = fname.startsWith("/") ? fname : (oldestDir + "/" + fname);
            size_t fSize = f.size();
            f.close();
            toDelete.push_back(fPath);
            uint64_t aligned = ((uint64_t)fSize + 65535ULL) & ~65535ULL;
            g_sdUsedBytes = (g_sdUsedBytes > aligned) ? (g_sdUsedBytes - aligned) : 0;
            f = dir.openNextFile();
        }
        dir.close();
        for (const auto& p : toDelete) { SD_FS.remove(p); vTaskDelay(1); }
        SD_FS.rmdir(oldestDir);
        freeMB = getCachedFreeMB();
    }
}

void writeSnapshotToSD(const uint8_t* buf,
                       size_t len,
                       SnapshotSource source) {
    if (!sdReady || !buf || len == 0) return;

    // FORENSICS RELAY: enrich the immutable source frame before storage.
    // Any failure is non-fatal: the original JPEG still proceeds to storage.
    bool forensicReady = false;
    uint8_t forensicSeg[1536];
    size_t forensicXmlLen = 0;
    const uint8_t* forensicXml = nullptr;

#if BIPOD_FORENSICS_ENABLED
    char snapSha256[65] = "";
    if (compute_jpeg_sha256_hex(buf, len, snapSha256, sizeof(snapSha256))) {
        int segLen = build_capture_xmp_segment(
            forensicSeg, sizeof(forensicSeg), snapSha256);
        static const char XMP_HDR[] = "http://ns.adobe.com/xap/1.0/\x00";
        const size_t xmpHdrLen = sizeof(XMP_HDR) - 1;
        if (segLen > 0 && (size_t)segLen > 4 + xmpHdrLen) {
            forensicXml = forensicSeg + 4 + xmpHdrLen;
            forensicXmlLen = (size_t)segLen - 4 - xmpHdrLen;
            forensicReady = true;
        } else {
            Serial.println("[FORENSICS] XMP generation failed; bypassing enrichment");
        }
    } else {
        Serial.println("[FORENSICS] SHA-256 failed; bypassing enrichment");
    }
#else
    Serial.println("[FORENSICS] Disabled by BIPOD_FORENSICS_ENABLED; direct storage");
#endif

    enforceRingBuffer();

    char folderPath[40];
    char filePath[96];
    struct tm timeinfo;

    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        snprintf(folderPath, sizeof(folderPath), "/%04d-%02d-%02d",
                 timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday);
        if (!SD_FS.exists(folderPath)) {
            if (!SD_FS.mkdir(folderPath)) {
                Serial.printf("[SD] mkdir failed: %s\n", folderPath);
                sdReady = false;
                return;
            }
        }
        snprintf(filePath, sizeof(filePath),
                 "%s/%c_%02d-%02d-%02d_%04lu.jpg",
                 folderPath,
                 snapshotSourceCode(source),
                 timeinfo.tm_hour,
                 timeinfo.tm_min,
                 timeinfo.tm_sec,
                 (unsigned long)(millis() % 10000));
    } else {
        if (!SD_FS.exists("/unsynced")) SD_FS.mkdir("/unsynced");
        snprintf(folderPath, sizeof(folderPath), "/unsynced/boot_%05lu",
                 (unsigned long)bootFolderId);
        if (!SD_FS.exists(folderPath)) {
            if (!SD_FS.mkdir(folderPath)) {
                Serial.printf("[SD] mkdir failed: %s\n", folderPath);
                sdReady = false;
                return;
            }
        }
        snprintf(filePath, sizeof(filePath),
                 "%s/%c_img_%06lu.jpg",
                 folderPath,
                 snapshotSourceCode(source),
                 (unsigned long)snapCount++);
    }
    strncpy(lastUsedFolder, folderPath, sizeof(lastUsedFolder) - 1);
    lastUsedFolder[sizeof(lastUsedFolder) - 1] = '\0';

    char tmpPath[104];
    snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", filePath);

    File file = SD_FS.open(tmpPath, FILE_WRITE);
    if (!file) { Serial.printf("[SD] open failed: %s\n", tmpPath); sdReady = false; return; }
    size_t written = file.write(buf, len);
    file.close();
    if (written != len) {
        Serial.printf("[SD] Short write\n");
        SD_FS.remove(tmpPath); sdReady = false; return;
    }
    if (!SD_FS.rename(tmpPath, filePath)) {
        Serial.printf("[SD] Rename failed\n");
        SD_FS.remove(tmpPath); sdReady = false; return;
    }
    g_sdUsedBytes += ((uint64_t)len + 65535ULL) & ~65535ULL;
    totalSavedSnaps++;

    // STORAGE COMMIT has succeeded. Persist the optional forensic sidecar
    // separately; its failure must not invalidate or remove the JPEG.
    if (forensicReady && forensicXml && forensicXmlLen > 0) {
        char sidecarPath[120];
        int pathLen = snprintf(sidecarPath, sizeof(sidecarPath),
                               "%s.capture.xmp", filePath);
        if (pathLen > 0 && (size_t)pathLen < sizeof(sidecarPath)) {
            File sf = SD_FS.open(sidecarPath, FILE_WRITE);
            if (sf) {
                size_t sidecarWritten = sf.write(forensicXml, forensicXmlLen);
                sf.close();
                if (sidecarWritten == forensicXmlLen) {
                    Serial.printf("[FORENSICS] SIDECAR_COMMITTED %s\n", sidecarPath);
                } else {
                    Serial.printf("[FORENSICS] SIDECAR_FAILED short write %s\n", sidecarPath);
                }
            } else {
                Serial.printf("[FORENSICS] SIDECAR_FAILED open %s\n", sidecarPath);
            }
        } else {
            Serial.println("[FORENSICS] SIDECAR_FAILED invalid path");
        }
    } else {
        Serial.println("[FORENSICS] BYPASSED; JPEG storage continues without sidecar");
    }

    if (!g_stolenMode) {
        Serial.printf("[SD] Saved: %s\n", filePath);
    }
}

bool tryRemountSD() {
    if (sdEjected) return false;
    if (sdReady) return true;
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    if (sdReady || sdEjected) { xSemaphoreGive(sdMutex); return sdReady; }

#if defined(BOARD_AI_THINKER)
    SD_MMC.end();
    bool ok = SD_MMC.begin("/sdcard", true);
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
    SD.end();
    bool ok = SD.begin(SD_CS_PIN, SPI, 40000000);
#endif
    if (!ok) { xSemaphoreGive(sdMutex); return false; }

    refreshSdSpaceCache();
    if (g_sdTotalBytes < 100ULL * 1024ULL * 1024ULL) {
#if defined(BOARD_AI_THINKER)
        SD_MMC.end();
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
        SD.end();
#endif
        g_sdTotalBytes = 0; g_sdUsedBytes = 0;
        xSemaphoreGive(sdMutex);
        return false;
    }
    if (!SD_FS.exists("/unsynced")) SD_FS.mkdir("/unsynced");
    sdReady = true;
    xSemaphoreGive(sdMutex);
    readTimeState();
    lastTimelapseQueueMs = 0;
    Serial.printf("[SD] Remounted. Total=%llu MB, Free=%llu MB\n",
                  (unsigned long long)(g_sdTotalBytes / (1024ULL * 1024ULL)),
                  (unsigned long long)getCachedFreeMB());
    return true;
}

// ==========================================
// 17. CAMERA INIT
// ==========================================
static void applyPersistedOrientation() {
    if (!g_nvsReady) return;
    sensor_t* s = esp_camera_sensor_get();
    if (!s) return;
    bool hm = g_nvs.getBool(TAMPER_NVS_KEY_HMIRROR, false);
    bool vf = g_nvs.getBool(TAMPER_NVS_KEY_VFLIP, false);
    s->set_hmirror(s, hm ? 1 : 0);
    s->set_vflip(s, vf ? 1 : 0);
    Serial.printf("[CAM] Orientation: hmirror=%d vflip=%d\n", hm, vf);
}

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
    config.frame_size   = CAM_FRAMESIZE;
    config.xclk_freq_hz = 17000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.jpeg_quality = CAM_JPEG_QUALITY;
    config.fb_count     = 1; // Safer PSRAM/framebuffer pressure profile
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
        if (s->id.PID == OV5640_PID) {
            s->set_brightness(s, 1);
            s->set_saturation(s, 0);
        }
    }
    applyPersistedOrientation();
    return true;
}

bool isValidJpeg(const uint8_t* buf, size_t len) {
    if (!buf) return false;
    if (len < MIN_VALID_JPEG_BYTES || len > MAX_JPEG_BYTES) return false;
    if (buf[0] != 0xFF || buf[1] != 0xD8) return false;
    if (buf[len - 2] != 0xFF || buf[len - 1] != 0xD9) return false;
    return true;
}

// ==========================================
// 17a. ESP32 CAPTURE-PROVENANCE
// ==========================================

static bool compute_jpeg_sha256_hex(const uint8_t* buf, size_t len,
                                    char* out_hex, size_t out_hex_cap) {
    if (!buf || len == 0 || !out_hex || out_hex_cap < 65) return false;

    uint8_t digest[32];
    const mbedtls_md_info_t* md_info =
        mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);

    if (!md_info) return false;

    mbedtls_md_context_t ctx;
    mbedtls_md_init(&ctx);

    bool success = false;

    if (mbedtls_md_setup(&ctx, md_info, 0) == 0 &&
        mbedtls_md_starts(&ctx) == 0 &&
        mbedtls_md_update(&ctx, buf, len) == 0 &&
        mbedtls_md_finish(&ctx, digest) == 0) {
        success = true;
    }

    mbedtls_md_free(&ctx);

    if (!success) return false;

    static const char* HEX_CHARS = "0123456789abcdef";

    for (int i = 0; i < 32; i++) {
        out_hex[i * 2]     = HEX_CHARS[(digest[i] >> 4) & 0x0F];
        out_hex[i * 2 + 1] = HEX_CHARS[digest[i] & 0x0F];
    }

    out_hex[64] = '\0';
    return true;
}


static int build_capture_xmp_segment(uint8_t* out, size_t out_cap,
                                     const char* jpeg_sha256) {
    if (!out || out_cap < 256) return 0;

    char mac_str[18] = "unknown";
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    const char* clock_source =
        ntpSuccessSinceBoot ? "ntp" :
        (g_state.last_epoch > 0 ? "estimate" : "unset");

    char proc_iso[24] = "unsynced";
    struct tm tmv;
    if (getLocalTime(&tmv, 5) && tmv.tm_year > (2024 - 1900)) {
        strftime(proc_iso, sizeof(proc_iso), "%Y-%m-%dT%H:%M:%S", &tmv);
    }

    char boot_reason_esc[32] = "unknown";
    const char* src = g_state.last_boot_reason;
    size_t oi = 0;
    for (size_t i = 0; src[i] && oi < sizeof(boot_reason_esc) - 1; i++) {
        char c = src[i];
        boot_reason_esc[oi++] =
            (c == '<' || c == '>' || c == '&' || c == '"' || c == '\'') ? '_' : c;
    }
    boot_reason_esc[oi] = '\0';

    char xml[1280];
    int n = snprintf(xml, sizeof(xml),
        "<?xpacket begin=\"\xEF\xBB\xBF\" id=\"W5M0MpCehiHzreSzNTczkc9d\"?>\n"
        "<x:xmpmeta xmlns:x=\"adobe:ns:meta/\">\n"
        "  <rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\">\n"
        "    <rdf:Description rdf:about=\"\"\n"
        "        xmlns:xmp=\"http://ns.adobe.com/xap/1.0/\"\n"
        "        xmlns:bipod-capture=\"%s\">\n"
        "      <xmp:CreatorTool>Bipod %s</xmp:CreatorTool>\n"
        "      <bipod-capture:CaptureTimestamp>%s</bipod-capture:CaptureTimestamp>\n"
        "      <bipod-capture:CaptureSHA256>%s</bipod-capture:CaptureSHA256>\n"
        "      <bipod-capture:ClockSource>%s</bipod-capture:ClockSource>\n"
        "      <bipod-capture:ClockEpochAtSync>%lld</bipod-capture:ClockEpochAtSync>\n"
        "      <bipod-capture:RebootsSinceSync>%lu</bipod-capture:RebootsSinceSync>\n"
        "      <bipod-capture:DeviceMAC>%s</bipod-capture:DeviceMAC>\n"
        "      <bipod-capture:Board>%s</bipod-capture:Board>\n"
        "      <bipod-capture:FirmwareVersion>%s</bipod-capture:FirmwareVersion>\n"
        "      <bipod-capture:BootCount>%lu</bipod-capture:BootCount>\n"
        "      <bipod-capture:BootFolderId>%05lu</bipod-capture:BootFolderId>\n"
        "      <bipod-capture:SnapshotSequence>%06lu</bipod-capture:SnapshotSequence>\n"
        "      <bipod-capture:LastBootReason>%s</bipod-capture:LastBootReason>\n"
        "      <bipod-capture:TamperState>%s</bipod-capture:TamperState>\n"
        "      <bipod-capture:SDCardTotalMB>%llu</bipod-capture:SDCardTotalMB>\n"
        "      <bipod-capture:SDCardFreeMB>%llu</bipod-capture:SDCardFreeMB>\n"
        "    </rdf:Description>\n"
        "  </rdf:RDF>\n"
        "</x:xmpmeta>\n"
        "<?xpacket end=\"w\"?>",
        CAPTURE_XMP_NS_URI,
        CAPTURE_FIRMWARE_VERSION,
        proc_iso,
        (jpeg_sha256 && jpeg_sha256[0]) ? jpeg_sha256 : "unavailable",
        clock_source,
        (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        mac_str,
        BOARD_NAME,
        CAPTURE_FIRMWARE_VERSION,
        (unsigned long)g_state.total_boots,
        (unsigned long)bootFolderId,
        (unsigned long)snapCount,
        boot_reason_esc,
        g_stolenMode ? "stolen" : "normal",
        (unsigned long long)(g_sdTotalBytes / (1024ULL * 1024ULL)),
        (unsigned long long)getCachedFreeMB());

    if (n <= 0 || n >= (int)sizeof(xml)) return 0;

    static const char XMP_HDR[] = "http://ns.adobe.com/xap/1.0/\x00";
    const size_t hdr_len = sizeof(XMP_HDR) - 1;
    const size_t body_len = hdr_len + (size_t)n;
    const size_t total = 2 + 2 + body_len;
    if (total > out_cap || body_len + 2 > 65535) return 0;

    size_t pos = 0;
    out[pos++] = 0xFF;
    out[pos++] = 0xE1;
    out[pos++] = (uint8_t)((body_len + 2) >> 8);
    out[pos++] = (uint8_t)((body_len + 2) & 0xFF);
    memcpy(out + pos, XMP_HDR, hdr_len); pos += hdr_len;
    memcpy(out + pos, xml, (size_t)n);   pos += (size_t)n;
    return (int)pos;
}


// ==========================================
// VISUAL ACTIVITY DETECTOR
// ==========================================

#if VISUAL_ACTIVITY_ENABLED

#if VISUAL_MAX_EVENTS_PER_DAY < 1
#error "VISUAL_MAX_EVENTS_PER_DAY must be at least 1"
#endif

#if VISUAL_GRID_COLUMNS < 1 || VISUAL_GRID_ROWS < 1
#error "Visual compensation grid dimensions must be positive"
#endif

static uint8_t* visualJpegBuf = nullptr;
static size_t visualJpegCap = 0;

static uint8_t* visualRgbBuf = nullptr;
static uint8_t* visualGrayCurrent = nullptr;
static uint8_t* visualGrayBaseline = nullptr;

static size_t visualPixelCount = 0;
static uint16_t visualWidth = 0;
static uint16_t visualHeight = 0;

static bool visualBaselineReady = false;
static uint32_t visualLastFrameCounter = 0;
static uint8_t visualConfirmCount = 0;

static bool visualHasTriggered = false;
static uint32_t visualLastTriggerMs = 0;

static uint32_t visualEventTimes[VISUAL_MAX_EVENTS_PER_DAY] = {};
static uint8_t visualEventHead = 0;
static uint8_t visualEventCount = 0;


// ------------------------------------------
// JPEG HEADER DIMENSION READER
// ------------------------------------------

static bool visualGetJpegDimensions(
    const uint8_t* data,
    size_t length,
    uint16_t& width,
    uint16_t& height
) {
    if (!data || length < 4) return false;

    if (data[0] != 0xFF || data[1] != 0xD8) {
        return false;
    }

    size_t pos = 2;

    while (pos + 1 < length) {

        // Find the next JPEG marker.
        if (data[pos] != 0xFF) {
            pos++;
            continue;
        }

        while (pos < length && data[pos] == 0xFF) {
            pos++;
        }

        if (pos >= length) return false;

        uint8_t marker = data[pos++];

        // Standalone markers have no length field.
        if (marker == 0xD8 ||
            marker == 0x01 ||
            (marker >= 0xD0 && marker <= 0xD7)) {
            continue;
        }

        // End of image or start of compressed scan.
        if (marker == 0xD9 || marker == 0xDA) {
            return false;
        }

        if (pos + 2 > length) return false;

        uint16_t segmentLength =
            ((uint16_t)data[pos] << 8) |
            data[pos + 1];

        if (segmentLength < 2 ||
            segmentLength > length - pos) {
            return false;
        }

        // JPEG Start Of Frame markers.
        bool isSof =
            marker == 0xC0 || marker == 0xC1 ||
            marker == 0xC2 || marker == 0xC3 ||
            marker == 0xC5 || marker == 0xC6 ||
            marker == 0xC7 ||
            marker == 0xC9 || marker == 0xCA ||
            marker == 0xCB ||
            marker == 0xCD || marker == 0xCE ||
            marker == 0xCF;

        if (isSof) {

            if (segmentLength < 7) return false;

            height =
                ((uint16_t)data[pos + 3] << 8) |
                data[pos + 4];

            width =
                ((uint16_t)data[pos + 5] << 8) |
                data[pos + 6];

            return width > 0 && height > 0;
        }

        pos += segmentLength;
    }

    return false;
}


// ------------------------------------------
// ANALYSIS BUFFER MANAGEMENT
// ------------------------------------------

static bool visualEnsureAnalysisBuffers(
    uint16_t width,
    uint16_t height
) {
    // Decoder output is 1/8 scale.
    size_t smallWidth = width / 8;
    size_t smallHeight = height / 8;

    if (smallWidth == 0 || smallHeight == 0) {
        return false;
    }

    if (smallWidth > SIZE_MAX / smallHeight) {
        return false;
    }

    size_t pixels = smallWidth * smallHeight;

    // Two grayscale images and one RGB565 image.
    if (pixels > VISUAL_MAX_ANALYSIS_BYTES / 4) {
        Serial.printf(
            "[VISUAL] Frame too large for analysis: %u x %u\n",
            width, height
        );
        return false;
    }

    if (pixels == visualPixelCount &&
        visualRgbBuf &&
        visualGrayCurrent &&
        visualGrayBaseline) {
        return true;
    }

    size_t rgbBytes = pixels * 2;

    uint8_t* newRgb = (uint8_t*)heap_caps_malloc(
        rgbBytes,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    uint8_t* newCurrent = (uint8_t*)heap_caps_malloc(
        pixels,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    uint8_t* newBaseline = (uint8_t*)heap_caps_malloc(
        pixels,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (!newRgb || !newCurrent || !newBaseline) {

        if (newRgb) heap_caps_free(newRgb);
        if (newCurrent) heap_caps_free(newCurrent);
        if (newBaseline) heap_caps_free(newBaseline);

        Serial.println("[VISUAL] PSRAM analysis allocation failed");
        return false;
    }

    if (visualRgbBuf) heap_caps_free(visualRgbBuf);
    if (visualGrayCurrent) heap_caps_free(visualGrayCurrent);
    if (visualGrayBaseline) heap_caps_free(visualGrayBaseline);

    visualRgbBuf = newRgb;
    visualGrayCurrent = newCurrent;
    visualGrayBaseline = newBaseline;

    visualPixelCount = pixels;
    visualWidth = width;
    visualHeight = height;

    visualBaselineReady = false;
    visualConfirmCount = 0;

    Serial.printf(
        "[VISUAL] Analysis resolution: %u x %u -> %u x %u\n",
        width,
        height,
        (unsigned)smallWidth,
        (unsigned)smallHeight
    );

    return true;
}


// ------------------------------------------
// RGB565 TO GRAYSCALE
// ------------------------------------------

static void visualConvertToGrayscale(
    const uint8_t* rgb565,
    uint8_t* grayscale,
    size_t pixels
) {
    const uint16_t* src = (const uint16_t*)rgb565;

    for (size_t i = 0; i < pixels; i++) {

        uint16_t pixel = src[i];

        uint8_t r5 = (pixel >> 11) & 0x1F;
        uint8_t g6 = (pixel >> 5) & 0x3F;
        uint8_t b5 = pixel & 0x1F;

        uint8_t r = (r5 * 255) / 31;
        uint8_t g = (g6 * 255) / 63;
        uint8_t b = (b5 * 255) / 31;

        grayscale[i] =
            (uint8_t)((77UL * r + 150UL * g + 29UL * b) >> 8);
    }
}


// ------------------------------------------
// LOCAL ILLUMINATION COMPENSATION
// ------------------------------------------

static uint8_t visualCalculateChangePercent(
    const uint8_t* current,
    const uint8_t* baseline,
    size_t width,
    size_t height
) {
    if (!current || !baseline || !width || !height) {
        return 0;
    }

    size_t changedPixels = 0;

    // Divide the image into local regions.
    // Each region has its own average brightness adjustment.
    for (size_t gy = 0; gy < VISUAL_GRID_ROWS; gy++) {

        size_t y0 = (gy * height) / VISUAL_GRID_ROWS;
        size_t y1 = ((gy + 1) * height) / VISUAL_GRID_ROWS;

        if (y1 <= y0) continue;

        for (size_t gx = 0; gx < VISUAL_GRID_COLUMNS; gx++) {

            size_t x0 = (gx * width) / VISUAL_GRID_COLUMNS;
            size_t x1 = ((gx + 1) * width) / VISUAL_GRID_COLUMNS;

            if (x1 <= x0) continue;

            int32_t differenceSum = 0;
            size_t regionPixels = 0;

            // Estimate the local illumination shift.
            for (size_t y = y0; y < y1; y++) {
                for (size_t x = x0; x < x1; x++) {

                    size_t index = y * width + x;

                    differenceSum +=
                        (int32_t)current[index] -
                        (int32_t)baseline[index];

                    regionPixels++;
                }
            }

            if (!regionPixels) continue;

            int32_t localBrightnessShift =
                differenceSum / (int32_t)regionPixels;

            // Count changes remaining after compensation.
            for (size_t y = y0; y < y1; y++) {
                for (size_t x = x0; x < x1; x++) {

                    size_t index = y * width + x;

                    int32_t difference =
                        (int32_t)current[index] -
                        (int32_t)baseline[index];

                    int32_t residual =
                        difference - localBrightnessShift;

                    if (abs(residual) >=
                        VISUAL_CHANGE_PIXEL_THRESHOLD) {
                        changedPixels++;
                    }
                }
            }
        }
    }

    size_t totalPixels = width * height;

    if (!totalPixels) return 0;

    return (uint8_t)(
        (changedPixels * 100UL) / totalPixels
    );
}


// ------------------------------------------
// BASELINE ADAPTATION
// ------------------------------------------

static void visualUpdateBaseline(
    const uint8_t* current,
    uint8_t* baseline,
    size_t pixels
) {
    if (!current || !baseline) return;

    for (size_t i = 0; i < pixels; i++) {

        int16_t oldValue = baseline[i];
        int16_t newValue = current[i];

        baseline[i] = (uint8_t)(
            oldValue +
            ((newValue - oldValue) / VISUAL_BASELINE_DIVISOR)
        );
    }
}


// ------------------------------------------
// ROLLING EVENT LIMIT
// ------------------------------------------

static uint8_t visualCountRecentEvents(uint32_t nowMs) {

    uint8_t recent = 0;

    for (uint8_t i = 0; i < visualEventCount; i++) {

        uint8_t index =
            (visualEventHead + VISUAL_MAX_EVENTS_PER_DAY -
             visualEventCount + i) %
            VISUAL_MAX_EVENTS_PER_DAY;

        if ((uint32_t)(nowMs - visualEventTimes[index]) <
            VISUAL_DAILY_WINDOW_MS) {
            recent++;
        }
    }

    return recent;
}


static void visualRecordEvent(uint32_t nowMs) {

    visualEventTimes[visualEventHead] = nowMs;

    visualEventHead =
        (visualEventHead + 1) % VISUAL_MAX_EVENTS_PER_DAY;

    if (visualEventCount < VISUAL_MAX_EVENTS_PER_DAY) {
        visualEventCount++;
    }
}


// ------------------------------------------
// SNAPSHOT QUEUE
// ------------------------------------------

static bool visualQueueSnapshot(
    const uint8_t* jpeg,
    size_t jpegLength
) {
    if (!jpeg || !jpegLength) return false;

    if (!sdReady || sdEjected || !sdMutex) {
        return false;
    }

    // Do not wait behind a potentially lengthy SD write.
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;
    }

    bool queued = false;

    if (sdReady &&
        !sdEjected &&
        !sdSnapPending) {

        if (jpegLength <= SIZE_MAX) {

            if (sdSnapCap < jpegLength || !sdSnapBuf) {

                uint8_t* newBuffer = nullptr;

                if (sdSnapBuf) {
                    newBuffer = (uint8_t*)heap_caps_realloc(
                        sdSnapBuf,
                        jpegLength,
                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                    );
                } else {
                    newBuffer = (uint8_t*)heap_caps_malloc(
                        jpegLength,
                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                    );
                }

                if (newBuffer) {
                    sdSnapBuf = newBuffer;
                    sdSnapCap = jpegLength;
                }
            }

            if (sdSnapBuf && sdSnapCap >= jpegLength) {

                memcpy(sdSnapBuf, jpeg, jpegLength);

                sdSnapLen = jpegLength;
                sdSnapSource = SNAP_SOURCE_VISUAL;

                // Set pending only after the complete copy.
                sdSnapPending = true;

                queued = true;
            }
        }
    }

    xSemaphoreGive(sdMutex);

    if (queued) {
        Serial.printf(
            "[VISUAL] Snapshot queued: %u bytes\n",
            (unsigned)jpegLength
        );
    }

    return queued;
}


// ------------------------------------------
// VISUAL ACTIVITY TASK
// ------------------------------------------

void visualActivityTask(void* pvParameters) {

    (void)pvParameters;

    Serial.println("[VISUAL] Activity detector started");

    // Allocate one reusable JPEG copy buffer.
    visualJpegCap = VISUAL_MAX_JPEG_BYTES;

    visualJpegBuf = (uint8_t*)heap_caps_malloc(
        visualJpegCap,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (!visualJpegBuf) {
        Serial.println("[VISUAL] JPEG buffer allocation failed");
        vTaskDelete(NULL);
        return;
    }

    uint32_t scanIntervalMs;

#if VISUAL_SCAN_LOW_POWER
    scanIntervalMs = VISUAL_SCAN_LOW_POWER_INTERVAL_MS;
#else
    scanIntervalMs = VISUAL_SCAN_INTERVAL_MS;
#endif

    if (scanIntervalMs < 250) scanIntervalMs = 250;

    while (true) {

        vTaskDelay(pdMS_TO_TICKS(scanIntervalMs));

        // ----------------------------------
        // Copy the latest shared camera frame.
        // ----------------------------------

        if (!frameMutex ||
            xSemaphoreTake(frameMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }

        size_t jpegLength = sharedJpegLen;
        uint32_t capturedFrameCounter = frameCounter;

        bool haveFrame =
            sharedJpegBuf &&
            jpegLength > 0 &&
            jpegLength <= visualJpegCap &&
            capturedFrameCounter != visualLastFrameCounter;

        if (haveFrame) {
            memcpy(visualJpegBuf, sharedJpegBuf, jpegLength);
            visualLastFrameCounter = capturedFrameCounter;
        }

        xSemaphoreGive(frameMutex);

        if (!haveFrame) {
            continue;
        }

        // ----------------------------------
        // Read actual JPEG dimensions.
        // ----------------------------------

        uint16_t jpegWidth = 0;
        uint16_t jpegHeight = 0;

        if (!visualGetJpegDimensions(
                visualJpegBuf,
                jpegLength,
                jpegWidth,
                jpegHeight)) {
            Serial.println("[VISUAL] Invalid JPEG dimensions");
            continue;
        }

        if (!visualEnsureAnalysisBuffers(
                jpegWidth,
                jpegHeight)) {
            continue;
        }

        size_t smallWidth = jpegWidth / 8;
        size_t smallHeight = jpegHeight / 8;
        size_t pixels = smallWidth * smallHeight;

        size_t rgbBytes = pixels * 2;

        // ----------------------------------
        // Decode JPEG at 1/8 scale.
        // ----------------------------------

        bool decoded = jpg2rgb565_bounded(
            visualJpegBuf,
            jpegLength,
            visualRgbBuf,
            rgbBytes,
            JPEG_IMAGE_SCALE_1_8
        );

        if (!decoded) {
            Serial.println("[VISUAL] JPEG decode failed");
            continue;
        }

        visualConvertToGrayscale(
            visualRgbBuf,
            visualGrayCurrent,
            pixels
        );

        // ----------------------------------
        // First frame establishes baseline.
        // ----------------------------------

        if (!visualBaselineReady) {

            memcpy(
                visualGrayBaseline,
                visualGrayCurrent,
                pixels
            );

            visualBaselineReady = true;
            visualConfirmCount = 0;

            Serial.println("[VISUAL] Baseline established");
            continue;
        }

        uint32_t nowMs = millis();

        // ----------------------------------
        // Respect cooldown and daily limit.
        // ----------------------------------

        bool coolingDown =
            visualHasTriggered &&
            (uint32_t)(nowMs - visualLastTriggerMs) <
                VISUAL_CHANGE_COOLDOWN_MS;

        uint8_t recentEvents =
            visualCountRecentEvents(nowMs);

        bool dailyLimitReached =
            recentEvents >= VISUAL_MAX_EVENTS_PER_DAY;

        if (coolingDown || dailyLimitReached) {

            visualUpdateBaseline(
                visualGrayCurrent,
                visualGrayBaseline,
                pixels
            );

            visualConfirmCount = 0;
            continue;
        }

        // ----------------------------------
        // Compensated visual comparison.
        // ----------------------------------

        uint8_t changedPercent =
            visualCalculateChangePercent(
                visualGrayCurrent,
                visualGrayBaseline,
                smallWidth,
                smallHeight
            );
        Serial.printf(
          "[VISUAL] changedPercent=%u\n",
            changedPercent
        );

        bool activityDetected =
            changedPercent >=
                VISUAL_CHANGE_PERCENT_THRESHOLD;

        if (!activityDetected) {

            visualConfirmCount = 0;

            // Slowly follow ordinary environmental changes.
            visualUpdateBaseline(
                visualGrayCurrent,
                visualGrayBaseline,
                pixels
            );

            continue;
        }

        if (visualConfirmCount < 255) {
            visualConfirmCount++;
        }

        Serial.printf(
            "[VISUAL] Change %u%% confirmation %u/%u\n",
            changedPercent,
            visualConfirmCount,
            VISUAL_CONFIRM_SCANS
        );

        if (visualConfirmCount < VISUAL_CONFIRM_SCANS) {
            continue;
        }

        // ----------------------------------
        // Queue the exact JPEG that triggered.
        // ----------------------------------

        if (visualQueueSnapshot(
                visualJpegBuf,
                jpegLength)) {

            visualLastTriggerMs = nowMs;
            visualHasTriggered = true;

            visualRecordEvent(nowMs);

            Serial.printf(
                "[VISUAL] EVENT accepted: %u%% change\n",
                changedPercent
            );

            // Establish a fresh baseline after the event.
            memcpy(
                visualGrayBaseline,
                visualGrayCurrent,
                pixels
            );

            visualConfirmCount = 0;
        } else {

            // Queue unavailable: do not count an event.
            // Keep the candidate pending for another scan.
            Serial.println(
                "[VISUAL] Snapshot not queued; will retry"
            );
        }
    }
}

#endif // VISUAL_ACTIVITY_ENABLED




// ==========================================
// 18. FREERTOS TASKS
// ==========================================
void cameraCaptureTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    uint32_t consecutiveCameraFailures = 0;

    while (true) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb && !isValidJpeg(fb->buf, fb->len)) {
            consecutiveCameraFailures++;
            Serial.printf("[CAM] Invalid JPEG discarded (%u bytes), consecutive failures=%lu\n",
                          (unsigned)fb->len, (unsigned long)consecutiveCameraFailures);
            esp_camera_fb_return(fb);
            if (consecutiveCameraFailures > 120) {
                Serial.println("[CAM] Repeated invalid JPEGs; restarting camera firmware");
                persistBeforeReboot("camera_invalid_jpeg_stalled");
                delay(200);
                ESP.restart();
            }
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (!fb) {
            consecutiveCameraFailures++;
            if (consecutiveCameraFailures > 120) {
                Serial.println("[CAM] Capture stalled, rebooting");
                persistBeforeReboot("camera_capture_stalled");
                delay(200);
                ESP.restart();
            }
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        consecutiveCameraFailures = 0;
        esp_task_wdt_reset();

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

        if (sdReady && !sdEjected && !sdSnapPending &&
            (millis() - lastTimelapseQueueMs >= FALLBACK_INTERVAL_MS)) {
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                if (fb->len > sdSnapCap) {
                    uint8_t* nb = (uint8_t*)heap_caps_realloc(sdSnapBuf, fb->len + 2048,
                                                              MALLOC_CAP_SPIRAM);
                    if (nb) { sdSnapBuf = nb; sdSnapCap = fb->len + 2048; }
                }
                if (sdSnapBuf && fb->len <= sdSnapCap && !sdSnapPending && !sdEjected) {
                    memcpy(sdSnapBuf, fb->buf, fb->len);
                    sdSnapLen = fb->len;
                    sdSnapSource = SNAP_SOURCE_TIMELAPSE;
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
    esp_task_wdt_add(NULL);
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
    const uint32_t CLIENT_TIMEOUT_MS = 5000;

    uint8_t* localCopy = (uint8_t*)heap_caps_malloc(160 * 1024,
                                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t localCap = localCopy ? 160 * 1024 : 0;
    size_t localLen = 0;
    uint32_t currentFrameId = 0;

    if (!localCopy) Serial.println("[STREAM] PSRAM alloc failed");
    Serial.println("[STREAM] Chunked task started");

    while (true) {
        esp_task_wdt_reset();
        if (streamServer.hasClient()) {
            WiFiClient newClient = streamServer.available();
            bool placed = false;
            for (int i = 0; i < MAX_CLIENTS; i++) {
                if (!activeClients[i] || !activeClients[i].connected()) {
                    if (activeClients[i]) activeClients[i].stop();
                    tx[i] = ClientTxState();
                    activeClients[i] = newClient;
                    activeClients[i].setNoDelay(true);
                    activeClients[i].setTimeout(2);
                    size_t hs = strlen(STREAM_HEADER);
                    size_t sent = activeClients[i].write((const uint8_t*)STREAM_HEADER, hs);
                    if (sent != hs) {
                        activeClients[i].stop();
                    } else {
                        Serial.printf("[STREAM] Client %d connected\n", i);
                        placed = true;
                    }
                    break;
                }
            }
            if (!placed) newClient.stop();
        }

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
            if (tx[i].sending) allIdle = false;
        }
        if (!anyClient || WiFi.status() != WL_CONNECTED) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (allIdle && frameMutex != NULL) {
            if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
                if (frameCounter != currentFrameId &&
                    sharedJpegLen > 0 && sharedJpegBuf != NULL) {
                    if (sharedJpegLen > localCap) {
                        uint8_t* nb = (uint8_t*)heap_caps_realloc(
                            localCopy, sharedJpegLen + 2048,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                        if (nb) { localCopy = nb; localCap = sharedJpegLen + 2048; }
                    }
                    if (localCopy && sharedJpegLen <= localCap) {
                        memcpy(localCopy, sharedJpegBuf, sharedJpegLen);
                        localLen = sharedJpegLen;
                        currentFrameId = frameCounter;
                    }
                }
                xSemaphoreGive(frameMutex);
            }
        }

        for (int i = 0; i < MAX_CLIENTS; i++) {
            WiFiClient& client = activeClients[i];
            ClientTxState& state = tx[i];
            if (!client || !client.connected()) continue;

            if (!state.sending && localLen > 0 &&
                state.frameId != currentFrameId && currentFrameId != 0) {
                int hdrLen = snprintf(state.header, sizeof(state.header),
                                      FRAME_HEADER, (unsigned)localLen);
                if (hdrLen <= 0 || (size_t)hdrLen >= sizeof(state.header)) {
                    client.stop(); state = ClientTxState(); continue;
                }
                state.headerLen = (size_t)hdrLen;
                state.headerOffset = 0;
                state.jpegOffset = 0;
                state.tailOffset = 0;
                state.frameId = currentFrameId;
                state.lastProgressMs = millis();
                state.sending = true;
            }
            if (!state.sending) continue;

            if (millis() - state.lastProgressMs > CLIENT_TIMEOUT_MS) {
                Serial.printf("[STREAM] Client %d timed out\n", i);
                client.stop();
                state = ClientTxState();
                continue;
            }

            const uint8_t* data = NULL;
            size_t remaining = 0;
            uint8_t segment = 0;

            if (state.headerOffset < state.headerLen) {
                data = (const uint8_t*)state.header + state.headerOffset;
                remaining = state.headerLen - state.headerOffset;
                segment = 1;
            } else if (state.jpegOffset < localLen) {
                data = localCopy + state.jpegOffset;
                remaining = localLen - state.jpegOffset;
                segment = 2;
            } else if (state.tailOffset < TAIL_LEN) {
                data = (const uint8_t*)FRAME_TAIL + state.tailOffset;
                remaining = TAIL_LEN - state.tailOffset;
                segment = 3;
            } else {
                state.sending = false;
                continue;
            }

            size_t chunk = (remaining > CHUNK_SIZE) ? CHUNK_SIZE : remaining;
            size_t written = client.write(data, chunk);

            if (written > 0) {
                state.lastProgressMs = millis();
                if (segment == 1) state.headerOffset += written;
                else if (segment == 2) state.jpegOffset += written;
                else if (segment == 3) state.tailOffset += written;
            } else {
                Serial.printf("[STREAM] Client %d write stalled, closing\n", i);
                client.stop();
                state = ClientTxState();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

#define PERIODIC_STATE_SAVE_MS STATE_MIN_INTERVAL_MS

void sdWriterTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    unsigned long lastPeriodicStateMs = millis();

    while (true) {
        esp_task_wdt_reset();

        if (sdSnapPending) { // Drain queued work even after eject has been requested
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
                if (sdSnapPending && sdSnapBuf && sdSnapLen > 0 && sdReady) {
                    writeSnapshotToSD(sdSnapBuf, sdSnapLen, sdSnapSource);
                    if (!sdReady) {
#if defined(BOARD_AI_THINKER)
                        SD_MMC.end();
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
                        SD.end();
#endif
                        g_sdTotalBytes = 0; g_sdUsedBytes = 0;
                    }
                }
                sdSnapPending = false;
                xSemaphoreGive(sdMutex);
            }
        }

        unsigned long nowMs = millis();
        bool stateOverdue = (nowMs - lastStateWriteMs >= STATE_FORCE_STALE_MS);
        bool periodicDue = (nowMs - lastPeriodicStateMs >= PERIODIC_STATE_SAVE_MS) || g_pendingStateSave;

        if (sdReady && !sdEjected && stateOverdue) {
            persistOfflineSecsToNVS();
            if (writeTimeState("periodic_forced")) {
                lastStateWriteMs = millis();
                lastPeriodicStateMs = lastStateWriteMs;
                g_pendingStateSave = false;
                Serial.println("[STATE] Forced stale save completed");
            }
        } else if (!sdSnapPending && sdReady && !sdEjected &&
                   periodicDue &&
                   (g_pendingStateSave || (nowMs - lastStateWriteMs >= STATE_MIN_INTERVAL_MS))) {
            persistOfflineSecsToNVS();
            if (writeTimeState(g_pendingStateSave ? "ntp_sync" : "periodic")) {
                lastStateWriteMs = millis();
                lastPeriodicStateMs = lastStateWriteMs;
                g_pendingStateSave = false;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void sdMonitorTask(void* pvParameters) {
    esp_task_wdt_add(NULL);
    bool loggedNoCard = false;
    while (true) {
        esp_task_wdt_reset();
        if (!sdReady) {
            if (tryRemountSD()) loggedNoCard = false;
            else if (!loggedNoCard && !sdEjected) {
                Serial.println("[SD] No card, polling every 2.5s");
                loggedNoCard = true;
            }
        } else {
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                if (SD_FS.totalBytes() == 0) {
                    Serial.println("[SD] Card removed, pausing timelapse");
                    sdReady = false;
                    loggedNoCard = false;
                    g_sdTotalBytes = 0; g_sdUsedBytes = 0;
#if defined(BOARD_AI_THINKER)
                    SD_MMC.end();
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
                    SD.end();
#endif
                }
                xSemaphoreGive(sdMutex);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2500));
    }
}

#if defined(HAS_ONBOARD_MIC)
bool initMic() {
    I2S.setPinsPdmRx(MIC_CLK_PIN, MIC_DATA_PIN);
    if (!I2S.begin(I2S_MODE_PDM_RX, AUDIO_SAMPLE_RATE,
                   I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
        Serial.println("[AUDIO] PDM I2S init failed");
        return false;
    }
    Serial.printf("[AUDIO] PDM mic ready (port %d, up to %d clients)\n",
                  AUDIO_PORT, AUDIO_MAX_CLIENTS);
    return true;
}

static int countAudioClients() {
    int count = 0;
    for (int i = 0; i < AUDIO_MAX_CLIENTS; i++) {
        if (audioClients[i] && audioClients[i].connected()) {
            count++;
        }
    }
    return count;
}

void audioStreamTask(void* pvParameters) {
    esp_task_wdt_add(NULL);

    uint8_t* pcmBuf = (uint8_t*)heap_caps_malloc(
        AUDIO_CHUNK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pcmBuf) {
        Serial.println("[AUDIO] PCM buffer alloc failed");
        esp_task_wdt_delete(NULL);
        vTaskDelete(NULL);
        return;
    }

    while (true) {
        esp_task_wdt_reset();

        if (audioServer.hasClient()) {
            WiFiClient newClient = audioServer.available();
            bool placed = false;
            for (int i = 0; i < AUDIO_MAX_CLIENTS; i++) {
                if (!audioClients[i] || !audioClients[i].connected()) {
                    if (audioClients[i]) audioClients[i].stop();
                    audioClients[i] = newClient;
                    audioClients[i].setNoDelay(true);
                    audioClients[i].setTimeout(2);

                    size_t hSent = audioClients[i].write(
                        (const uint8_t*)AUDIO_HTTP_HEADER, strlen(AUDIO_HTTP_HEADER));
                    size_t wSent = audioClients[i].write(WAV_HEADER, sizeof(WAV_HEADER));

                    if (hSent == strlen(AUDIO_HTTP_HEADER) && wSent == sizeof(WAV_HEADER)) {
                        Serial.printf("[AUDIO] Client %d connected (%d/%d active)\n",
                                      i, countAudioClients(), AUDIO_MAX_CLIENTS);
                        WiFi.setSleep(false);
                        placed = true;
                    } else {
                        audioClients[i].stop();
                    }
                    break;
                }
            }
            if (!placed) {
                Serial.println("[AUDIO] Max audio clients reached; rejecting");
                newClient.stop();
            }
        }

        static int s_prevActiveCount = 0;
        int activeCount = 0;
        for (int i = 0; i < AUDIO_MAX_CLIENTS; i++) {
            if (audioClients[i]) {
                if (!audioClients[i].connected()) {
                    audioClients[i].stop();
                } else {
                    activeCount++;
                }
            }
        }
        if (activeCount == 0 && s_prevActiveCount > 0) {
            WiFi.setSleep(true);
            Serial.println("[AUDIO] Last client left; modem sleep re-enabled");
        }
        s_prevActiveCount = activeCount;

        size_t bytesRead = I2S.readBytes((char*)pcmBuf, AUDIO_CHUNK_BYTES);
        if (bytesRead == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        int16_t* samples = (int16_t*)pcmBuf;
        size_t sampleCount = bytesRead / sizeof(int16_t);
        uint64_t sumSq = 0;

        for (size_t s = 0; s < sampleCount; s++) {
            int32_t boosted = (int32_t)samples[s] * AUDIO_GAIN;
            if (boosted > 32767) boosted = 32767;
            if (boosted < -32768) boosted = -32768;
            int16_t finalSample = (int16_t)boosted;
            samples[s] = finalSample;
            sumSq += (uint64_t)((int32_t)finalSample * (int32_t)finalSample);
        }

        float rms = sampleCount > 0
            ? sqrtf((float)sumSq / (float)sampleCount)
            : 0.0f;
        g_lastAudioRms = rms;

        unsigned long nowMs = millis();
        if (s_noiseWindowStartMs == 0 ||
            (nowMs - s_noiseWindowStartMs >= NOISE_DAILY_WINDOW_MS)) {
            s_noiseWindowStartMs = nowMs;
            s_noiseWindowTriggers = 0;
        }

        if (rms >= NOISE_RMS_THRESHOLD &&
            (nowMs - s_lastNoiseTriggerMs >= NOISE_TRIGGER_COOLDOWN_MS) &&
            s_noiseWindowTriggers < NOISE_MAX_DAILY_TRIGGERS &&
            !sdEjected && sdReady && !sdSnapPending) {

            bool queued = false;
            // Lock order is frameMutex -> sdMutex. The SD writer never takes
            // frameMutex, so it cannot form a reverse-order deadlock.
            if (frameMutex &&
                xSemaphoreTake(frameMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                size_t jpegLen = sharedJpegLen;
                if (sharedJpegBuf && jpegLen > 0 && jpegLen <= MAX_JPEG_BYTES &&
                    isValidJpeg(sharedJpegBuf, jpegLen) &&
                    xSemaphoreTake(sdMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                    if (!sdSnapPending && sdReady && !sdEjected) {
                        size_t needed = jpegLen + 2048;
                        if (sdSnapCap < needed) {
                            uint8_t* grown = (uint8_t*)heap_caps_realloc(
                                sdSnapBuf, needed,
                                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                            if (grown) {
                                sdSnapBuf = grown;
                                sdSnapCap = needed;
                            }
                        }
                        if (sdSnapBuf && sdSnapCap >= jpegLen) {
                            memcpy(sdSnapBuf, sharedJpegBuf, jpegLen);
                            sdSnapLen = jpegLen;
                            sdSnapSource = SNAP_SOURCE_AUDIO;
                            sdSnapPending = true;
                            queued = true;
                        }
                    }
                    xSemaphoreGive(sdMutex);
                }
                xSemaphoreGive(frameMutex);
            }

            if (queued) {
                s_lastNoiseTriggerMs = nowMs;
                s_noiseWindowTriggers++;
                g_noiseTriggerCount++;
                Serial.printf("[AUDIO] Loud trigger rms=%.1f (daily %lu/%u)\n",
                              rms, (unsigned long)s_noiseWindowTriggers,
                              (unsigned)NOISE_MAX_DAILY_TRIGGERS);
            }
        }

        if (activeCount > 0 && WiFi.status() == WL_CONNECTED) {
            for (int i = 0; i < AUDIO_MAX_CLIENTS; i++) {
                if (audioClients[i] && audioClients[i].connected()) {
                    size_t written = audioClients[i].write(pcmBuf, bytesRead);
                    if (written == 0) {
                        Serial.printf("[AUDIO] Client %d write stalled, closing\n", i);
                        audioClients[i].stop();
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
#endif

// ==========================================
// 19. SETUP
// ==========================================
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Bipod ESP32 Camera ===");

    // --- Watchdog ---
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

    if (wdtErr != ESP_OK) {
        Serial.printf("[SYS] WDT init: 0x%x\n", wdtErr);
    }
    esp_task_wdt_add(NULL);

    // --- Mutexes ---
    frameMutex = xSemaphoreCreateMutex();
    sdMutex    = xSemaphoreCreateMutex();
    stateMutex = xSemaphoreCreateMutex();
    nvsMutex   = xSemaphoreCreateMutex();

    if (!frameMutex || !sdMutex || !stateMutex || !nvsMutex) {
        Serial.println("[FATAL] Mutex create failed");
        ESP.restart();
        return;
    }

    // --- NVS + restore persisted offline counter ---
    initNVS();

    if (g_nvsReady) {
        g_persistedOfflineSecs =
            g_nvs.getULong64(TAMPER_NVS_KEY_OFFLINE_SECS, 0);
    }

    g_lastOfflineTickMs =
        (uint64_t)(esp_timer_get_time() / 1000ULL);

    // --- SD mount ---
    sdReady = initSD();

    // --- Time state from SD ---
    char prevSelfReason[24] = "";

    if (sdReady) {
        bool had_state = readTimeState();

        strncpy(
            prevSelfReason,
            g_state.last_boot_reason,
            sizeof(prevSelfReason) - 1
        );
        prevSelfReason[sizeof(prevSelfReason) - 1] = '\0';

        Serial.printf(
            "[STATE] prev: last_epoch=%lld sync_epoch=%lld "
            "total_boots=%lu prev_boot=%s\n",
            (long long)g_state.last_epoch,
            (long long)g_state.sync_epoch,
            (unsigned long)g_state.total_boots,
            g_state.last_boot_reason
        );

        if (had_state) {
            g_state.reboots_since_sync++;
            g_state.total_boots++;

            if (g_state.last_epoch > 0) {
                time_t estimate =
                    g_state.last_epoch + REBOOT_OVERHEAD_S;

                struct timeval tv = {
                    .tv_sec = estimate,
                    .tv_usec = 0
                };

                settimeofday(&tv, nullptr);

                Serial.printf(
                    "[STATE] seeded clock: ~%lld\n",
                    (long long)estimate
                );
            }
        } else {
            g_state.total_boots = 1;
        }
    }

    // --- Monotonic boot counter persisted in NVS ---
    {
        uint32_t ctr = 0;

        if (g_nvsReady) {
            ctr = g_nvs.getUInt(TAMPER_NVS_KEY_BOOT_CTR, 0);
            ctr = (ctr + 1) % 100000;
            g_nvs.putUInt(TAMPER_NVS_KEY_BOOT_CTR, ctr);
        } else {
            ctr = esp_random() % 100000;
        }

        bootFolderId = ctr;

        Serial.printf(
            "[SYS] Boot folder id: %05lu\n",
            (unsigned long)bootFolderId
        );
    }

    uint64_t jitterMs =
        (uint64_t)(esp_random() % 3600ULL) * 1000ULL;

    scheduledRebootMs =
        (uint64_t)millis() + REBOOT_INTERVAL_MS + jitterMs;

    // --- Camera init (always, even in stolen mode) ---
    Serial.printf(
        "\n[MEM] PSRAM detected: %s\n",
        psramFound() ? "YES" : "NO"
    );

    Serial.printf(
        "[MEM] PSRAM free: %u KB\n",
        (unsigned)(ESP.getFreePsram() / 1024)
    );

    if (!initCamera()) {
        Serial.println("[ERR] Camera init failed -> reboot in 10s");
        persistBeforeReboot("camera_init_failed");
        delay(10000);
        ESP.restart();
        return;
    }

    // ==========================================
    // OFFLINE TAMPER CHECK
    // ==========================================
    if (checkTamperWipe(false)) {
        enterStolenMode();
        Serial.println("[STOLEN] Camera + SD timelapse will continue");
    }

    logBootReason();

    if (sdReady) {
        appendRebootLog(
            resetReasonString(esp_reset_reason()),
            prevSelfReason
        );
    }

    // ==========================================
    // WI-FI + WEB SERVERS (skipped if tampered)
    // ==========================================
    if (!g_stolenMode) {
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(true);

        char hostBuf[32];

        if (strlen(DEVICE_HOSTNAME) > 0) {
            snprintf(
                hostBuf,
                sizeof(hostBuf),
                "%s",
                DEVICE_HOSTNAME
            );
        } else {
            uint64_t mac = ESP.getEfuseMac();

            snprintf(
                hostBuf,
                sizeof(hostBuf),
                "esp32cam-%04X",
                (uint16_t)(mac >> 32)
            );
        }

        WiFi.setHostname(hostBuf);

        Serial.printf("[SYS] Hostname: %s\n", hostBuf);

#if USE_STATIC_IP
        if (!WiFi.config(
                STATIC_IP,
                STATIC_GATEWAY,
                STATIC_SUBNET,
                STATIC_DNS1
            )) {
            Serial.println("[WIFI] Static IP config failed");
        }
#endif

        char ssid1[64] = {0}, pass1[128] = {0};
        char ssid2[64] = {0}, pass2[128] = {0};

        bool haveProfiles = loadStoredWiFiProfiles(
            ssid1, sizeof(ssid1),
            pass1, sizeof(pass1),
            ssid2, sizeof(ssid2),
            pass2, sizeof(pass2)
        );

        if (!haveProfiles) {
            bool seededAlready =
                g_nvsReady &&
                g_nvs.getBool(TAMPER_NVS_KEY_FACTORY_SEEDED, false);

            if (!seededAlready && FACTORY_SSID1[0] != '\0') {
                Serial.println(
                    "[WIFI] First boot detected, "
                    "seeding factory credentials into NVS"
                );

                saveStoredWiFiProfiles(
                    FACTORY_SSID1,
                    FACTORY_PASS1,
                    FACTORY_SSID2,
                    FACTORY_PASS2
                );

                g_nvs.putBool(
                    TAMPER_NVS_KEY_FACTORY_SEEDED,
                    true
                );

                haveProfiles = loadStoredWiFiProfiles(
                    ssid1, sizeof(ssid1),
                    pass1, sizeof(pass1),
                    ssid2, sizeof(ssid2),
                    pass2, sizeof(pass2)
                );
            }

            if (!haveProfiles) {
                Serial.println("[WIFI] No stored profiles available");
            }
        } else {
            Serial.printf(
                "[WIFI] NVS profiles: primary=\"%s\" secondary=\"%s\"\n",
                ssid1[0] ? ssid1 : "(none)",
                ssid2[0] ? ssid2 : "(none)"
            );
        }

#if FORCE_WPA3_PMF
        WiFi.setMinSecurity(WIFI_AUTH_WPA3_PSK);

        wifi_config_t wifi_cfg = {};

        if (esp_wifi_get_config(WIFI_IF_STA, &wifi_cfg) == ESP_OK) {
            wifi_cfg.sta.pmf_cfg.capable = true;
            wifi_cfg.sta.pmf_cfg.required = true;
            esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
        }
#endif

        bool connected = false;

        if (ssid1[0]) {
            Serial.printf(
                "[WIFI] Trying primary \"%s\"...\n",
                ssid1
            );

            WiFi.begin(ssid1, pass1);

            unsigned long start = millis();

            while (
                WiFi.status() != WL_CONNECTED &&
                millis() - start < 10000
            ) {
                esp_task_wdt_reset();
                delay(250);
            }

            if (WiFi.status() == WL_CONNECTED) {
                connected = true;
                Serial.println("[WIFI] Primary connected");
            }
        }

        if (!connected && ssid2[0]) {
            Serial.printf(
                "[WIFI] Trying secondary \"%s\"...\n",
                ssid2
            );

            WiFi.disconnect(true);
            delay(100);
            WiFi.begin(ssid2, pass2);

            unsigned long start = millis();

            while (
                WiFi.status() != WL_CONNECTED &&
                millis() - start < 10000
            ) {
                esp_task_wdt_reset();
                delay(250);
            }

            if (WiFi.status() == WL_CONNECTED) {
                connected = true;
                Serial.println("[WIFI] Secondary connected");
            }
        }

        if (connected) {
            g_wifiOnline = true;
            updateOfflineTracker(true);

            String ipStr = WiFi.localIP().toString();

            Serial.printf(
                "[WIFI] Connected! IP: %s | HTTP: http://%s/ | "
                "Stream: http://%s:%d/\n",
                ipStr.c_str(),
                ipStr.c_str(),
                ipStr.c_str(),
                STREAM_PORT
            );

            triggerNtpSync(true);
        } else {
            g_wifiOnline = false;
            updateOfflineTracker(false);

            WiFi.disconnect(true);
            WiFi.mode(WIFI_OFF);

            Serial.println(
                "[WIFI] All profiles failed. "
                "Offline mode: Wi-Fi radio off."
            );
        }

        if (!g_stolenMode) {
            if (sdReady) {
                writeTimeState("power_on");
            }

            httpServer.on("/",            HTTP_GET,  handleHttpRoot);
            httpServer.on("/jpg",         HTTP_GET,  handleHttpJpg);
            httpServer.on("/trigger",     HTTP_GET,  handleHttpTrigger);
            httpServer.on("/status",      HTTP_GET,  handleHttpStatus);
            httpServer.on("/reboots",     HTTP_GET,  handleHttpReboots);
            httpServer.on("/eject",       HTTP_GET,  handleHttpEject);
            httpServer.on("/remount",     HTTP_GET,  handleHttpRemount);
            httpServer.on("/wifi",        HTTP_GET,  handleHttpWifi);
            httpServer.on("/wifi",        HTTP_POST, handleHttpWifi);
            httpServer.on("/orientation", HTTP_GET,  handleHttpOrientation);
            httpServer.on("/orientation", HTTP_POST, handleHttpOrientation);

            httpServer.begin();
            streamServer.begin();

#if defined(HAS_ONBOARD_MIC)
            if (initMic()) {
                audioServer.begin();

                if (xTaskCreatePinnedToCore(
                        audioStreamTask,
                        "AudioStream",
                        4096,
                        NULL,
                        2,
                        NULL,
                        0
                    ) != pdPASS) {
                    Serial.println("[AUDIO] ERROR: Task creation failed");
                }
            }
#endif
        } else {
            if (sdReady) {
                writeTimeState("stolen_mode_ntp_triggered");
            }

            Serial.println("[STOLEN] Wi-Fi and web server disabled");
        }
    } else {
        if (sdReady) {
            writeTimeState("stolen_mode_power_on");
        }

        Serial.println("[STOLEN] Wi-Fi and web server disabled");
    }

    // ==========================================
    // BACKGROUND TASKS
    // ==========================================

    // Camera capture producer (Core 1)
    if (xTaskCreatePinnedToCore(
            cameraCaptureTask,
            "CamCapture",
            8192,
            NULL,
            2,
            NULL,
            1
        ) != pdPASS) {
        Serial.println("[FATAL] Camera task creation failed");
        ESP.restart();
        return;
    }

    // Streaming consumer (Core 0)
    if (xTaskCreatePinnedToCore(
            streamPushTask,
            "StreamPush",
            8192,
            NULL,
            1,
            NULL,
            0
        ) != pdPASS) {
        Serial.println("[ERR] Stream task creation failed");
    }

    // SD snapshot writer (Core 0)
    if (xTaskCreatePinnedToCore(
            sdWriterTask,
            "SDWriter",
            10240,
            NULL,
            1,
            NULL,
            0
        ) != pdPASS) {
        Serial.println("[FATAL] SD writer task creation failed");
        ESP.restart();
        return;
    }

    // SD monitoring (Core 0)
    if (xTaskCreatePinnedToCore(
            sdMonitorTask,
            "SDMonitor",
            4096,
            NULL,
            1,
            NULL,
            0
        ) != pdPASS) {
        Serial.println("[ERR] SD monitor task creation failed");
    }

    // ==========================================
    // OPTIONAL VISUAL ACTIVITY MONITORING
    // ==========================================
#if VISUAL_ACTIVITY_ENABLED

    if (xTaskCreatePinnedToCore(
            visualActivityTask,
            "VisualActivity",
            8192,
            NULL,
            1,
            NULL,
            1
        ) != pdPASS) {

        Serial.println("[VISUAL] ERROR: Task creation failed");
    }

#else

    Serial.println("[VISUAL] Activity monitoring disabled");

#endif

    Serial.println("[SYS] Setup complete");
}


// ==========================================
// 20. LOOP
// ==========================================
void loop() {
    esp_task_wdt_reset();

    bool connected = (!g_stolenMode) && (WiFi.status() == WL_CONNECTED);
    updateOfflineTracker(connected);

    if (!g_stolenMode) {
        httpServer.handleClient();
        markNtpSuccessFromBackground();
    }

    uint64_t uptimeMs = (uint64_t)(esp_timer_get_time() / 1000ULL);

    if (uptimeMs >= scheduledRebootMs) {
        Serial.println("[SYS] 14-day scheduled maintenance reboot");
        persistBeforeReboot("scheduled");
        delay(200);
        ESP.restart();
    }

    static bool lastTrySecondary = false;
    static bool wifiRetryActive = false;
    static unsigned long wifiRetryStartMs = 0;

    if (!g_stolenMode) {
        if (WiFi.status() == WL_CONNECTED) {
            if (!g_wifiOnline) {
                g_wifiOnline = true;
                WiFi.setSleep(true);
                triggerNtpSync(true);
                if (!g_stolenMode) {
                    recordWiFiSuccess();
                    Serial.printf("[WIFI] Reconnected: %s\n", WiFi.localIP().toString().c_str());
                }
            } else if (ntpSynced && (millis() - lastNtpRefreshMs >= NTP_REFRESH_INTERVAL_MS)) {
                lastNtpRefreshMs = millis();
                recordWiFiSuccess();
                triggerNtpSync(false);
            }
            wifiRetryActive = false;
        } else if (g_wifiOnline) {
            g_wifiOnline = false;
        }

        if (millis() - lastWifiCheckMs > 15000) {
            lastWifiCheckMs = millis();

            if (!wifiRetryActive && WiFi.status() != WL_CONNECTED) {
                char s1[64] = {0}, p1[128] = {0}, s2[64] = {0}, p2[128] = {0};
                loadStoredWiFiProfiles(s1, sizeof(s1), p1, sizeof(p1),
                                       s2, sizeof(s2), p2, sizeof(p2));

                const char* useSsid = nullptr;
                const char* usePass = nullptr;
                if (!lastTrySecondary && s1[0]) {
                    useSsid = s1; usePass = p1;
                } else if (s2[0]) {
                    useSsid = s2; usePass = p2;
                } else if (s1[0]) {
                    useSsid = s1; usePass = p1;
                } else {
                    useSsid = nullptr;
                    usePass = nullptr;
                }

                if (!useSsid || !useSsid[0]) {
                    wifiRetryActive = false;
                } else {
                    WiFi.mode(WIFI_STA);
                    WiFi.setSleep(true);
                    WiFi.disconnect();
                    WiFi.begin(useSsid, usePass);
                    lastTrySecondary = !lastTrySecondary;
                    wifiRetryActive = true;
                    wifiRetryStartMs = millis();

                    Serial.printf(
                        "[WIFI] Starting bounded reconnect attempt to \"%s\"...\n",
                        useSsid
                    );
                }
            } else if (wifiRetryActive && millis() - wifiRetryStartMs >= 10000) {
                WiFi.disconnect(true);
                WiFi.mode(WIFI_OFF);
                wifiRetryActive = false;
                g_wifiOnline = false;
                Serial.println("[WIFI] Reconnect timeout. Wi-Fi radio off for low power.");
            }
        }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
}
