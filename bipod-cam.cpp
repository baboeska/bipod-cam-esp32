/*
  ============================================================
  BIPOD-CAM
  Build: ESP-IDF with Arduino-ESP32 component
  ESP32 Camera Streaming and Timelapse Firmware
  ============================================================

  Supported Boards:
    - AI-Thinker ESP32-CAM
    - Seeed XIAO ESP32-S3 Sense

  Features:
    * Multi-client MJPEG streaming (up to 5 clients)
    * Timelapse to SD card at fixed interval
    * Snapshot on loud noise or sufficient image change %
    * Hot-swap SD support (safe eject via web)
    * Wi-Fi credentials editable via web
    * Camera orientation (hmirror/vflip) editable via web, persisted to NVS
    * Persistent time state + reboot history log (survives reboot via SD)
    * Noise-triggered snapshot (mic -> RMS -> SD, up to 12/day)
    * Local illumination-compensated visual activity detector
    * Watchdog supervision on all critical tasks

  Change BOARD_* macro below to compile for another board.
  ============================================================
*/

#include <Arduino.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <algorithm>
#include <vector>
#include <math.h>
#include <cstring>
#include <cstdlib>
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
#include "esp_mac.h"
#include "img_converters.h"
#include "WiFi.h"

// ==========================================
// BOARD SELECTION — change this line
// ==========================================
//#define BOARD_AI_THINKER
#define BOARD_XIAO_ESP32S3_SENSE

// ==========================================
// 1. WIFI, IDENTITY & NETWORK
// ==========================================
const char* FACTORY_SSID1 = "wifi1";
const char* FACTORY_PASS1 = "pass1";

const char* FACTORY_SSID2 = "wifi2";
const char* FACTORY_PASS2 = "pass2";

const char* DEVICE_HOSTNAME = "";   // "" = auto "esp32cam-XXXX" from MAC

#define USE_STATIC_IP       false
IPAddress STATIC_IP         (192, 168, 1, 101);
IPAddress STATIC_GATEWAY    (192, 168, 1, 1);
IPAddress STATIC_SUBNET     (255, 255, 255, 0);
IPAddress STATIC_DNS1       (192, 168, 1, 1);

#define FORCE_WPA3_PMF      true

// ==========================================
// 2. NTP & TIMEZONE
// ==========================================
const char* NTP_PRIMARY     = "192.168.1.1";
const char* NTP_SECONDARY   = "nz.pool.ntp.org";
const char* TZ_INFO         = "NZST-12NZDT-13,M9.5.0/2,M4.1.0/3";

#define NTP_REFRESH_INTERVAL_MS  (3600UL * 1000UL)

// ==========================================
// 3. STREAM, HTTP, SD & WATCHDOG
// ==========================================
#define HTTP_PORT               80
#define STREAM_PORT             81
#define MAX_CLIENTS             5
#define MIN_FREE_SPACE_MB       250
#define WDT_TIMEOUT_S           30
#define REBOOT_INTERVAL_MS      (14ULL * 24ULL * 3600ULL * 1000ULL)

#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE           FRAMESIZE_SVGA
#endif
#ifndef CAM_JPEG_QUALITY
#define CAM_JPEG_QUALITY        30
#endif

#ifndef FALLBACK_INTERVAL_S
#define FALLBACK_INTERVAL_S     40
#endif
#define FALLBACK_INTERVAL_MS    (FALLBACK_INTERVAL_S * 1000UL)

// ==========================================
// 4. JPEG SAFETY LIMITS
// ==========================================
#define MAX_JPEG_BYTES           (512UL * 1024UL)
#define MIN_VALID_JPEG_BYTES     512
#define JPEG_BUFFER_CAPACITY     (512UL * 1024UL)

// ==========================================
// ACTIVITY CAPTURE SETTINGS
// ==========================================
#define AUDIO_MAX_EVENTS_PER_DAY       24
#define VISUAL_MAX_EVENTS_PER_DAY      24

#define AUDIO_RMS_THRESHOLD             4500.0f
#define AUDIO_TRIGGER_COOLDOWN_MS       60000UL
#define VISUAL_ACTIVITY_ENABLED          1
#define VISUAL_SCAN_LOW_POWER             0
#define VISUAL_SCAN_INTERVAL_MS           1500UL
#define VISUAL_SCAN_LOW_POWER_INTERVAL_MS 5000UL
#define VISUAL_CHANGE_PIXEL_THRESHOLD     15
#define VISUAL_CHANGE_PERCENT_THRESHOLD   13
#define VISUAL_CHANGE_COOLDOWN_MS         60000UL

// ==========================================
// VISUAL ACTIVITY DETECTION
// ==========================================
#ifndef VISUAL_CONFIRM_SCANS
#define VISUAL_CONFIRM_SCANS             1
#endif

#ifndef VISUAL_MAX_JPEG_BYTES
#define VISUAL_MAX_JPEG_BYTES            (512UL * 1024UL)
#endif

#ifndef VISUAL_MAX_ANALYSIS_BYTES
#define VISUAL_MAX_ANALYSIS_BYTES        (256UL * 1024UL)
#endif

#ifndef VISUAL_GRID_COLUMNS
#define VISUAL_GRID_COLUMNS              8
#endif

#ifndef VISUAL_GRID_ROWS
#define VISUAL_GRID_ROWS                 8
#endif

#ifndef VISUAL_BASELINE_DIVISOR
#define VISUAL_BASELINE_DIVISOR          16
#endif

// ==========================================
// 5. PERSISTENT CONFIGURATION
// ==========================================
#define APP_NVS_NAMESPACE             "bipodcfg"
#define APP_NVS_KEY_SSID1              "ssid1"
#define APP_NVS_KEY_PASS1              "pass1"
#define APP_NVS_KEY_SSID2              "ssid2"
#define APP_NVS_KEY_PASS2              "pass2"
#define APP_NVS_KEY_BOOT_CTR           "boot_ctr"
#define APP_NVS_KEY_FACTORY_SEEDED     "factory_seeded"
#define APP_NVS_KEY_HMIRROR            "hmirror"
#define APP_NVS_KEY_VFLIP              "vflip"
#define APP_NVS_KEY_FRAMESIZE          "framesize"
#define APP_NVS_KEY_PERSISTED_STATE   "state_v1"
#define APP_NVS_KEY_EPOCH              "epoch"
#define APP_NVS_STATE_VERSION          1U
#define NVS_EPOCH_CHECKPOINT_MS        (60UL * 1000UL)
#define ACTIVITY_QUOTA_WINDOW_SECONDS  86400LL

// ==========================================
// 6. BOARD HARDWARE DEFINITIONS & PROFILE
// ==========================================
#if defined(BOARD_AI_THINKER)
  #define BOARD_HAS_MICROPHONE 0
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
  #define BOARD_HAS_MICROPHONE 1
#endif

#if !defined(BOARD_AI_THINKER) && !defined(BOARD_XIAO_ESP32S3_SENSE)
  #error "Define BOARD_AI_THINKER or BOARD_XIAO_ESP32S3_SENSE at top of file"
#endif

enum SdBusType : uint8_t {
    SD_BUS_MMC_1BIT,
    SD_BUS_SPI
};

struct BoardProfile {
    const char* name;
    SdBusType sdBus;
    int sdCsPin;
    int sdSckPin;
    int sdMisoPin;
    int sdMosiPin;
    uint32_t sdSpiHz;
    int pwdnPin;
    int resetPin;
    int xclkPin;
    int siodPin;
    int siocPin;
    int y2Pin, y3Pin, y4Pin, y5Pin, y6Pin, y7Pin, y8Pin, y9Pin;
    int vsyncPin;
    int hrefPin;
    int pclkPin;
    int statusLedPin;
    bool statusLedActiveHigh;
    bool hasMic;
    int micClkPin;
    int micDataPin;
    uint32_t audioSampleRate;
    size_t audioChunkBytes;
    int audioGain;
};

#if defined(BOARD_AI_THINKER)
  #include "SD_MMC.h"
  #define SD_FS SD_MMC
  #define BOARD_NAME "AI_THINKER_ESP32_CAM"
  static constexpr BoardProfile ACTIVE_BOARD = {
      BOARD_NAME, SD_BUS_MMC_1BIT,
      -1, -1, -1, -1, 0,
      32, -1, 0, 26, 27,
      5, 18, 19, 21, 36, 39, 34, 35,
      25, 23, 22,
      4, true,
      false, -1, -1, 0, 0, 1
  };
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
  #include "FS.h"
  #include "SD.h"
  #include "SPI.h"
  #define SD_FS SD
  #define BOARD_NAME "XIAO_ESP32S3_SENSE"
  #if defined(LED_BUILTIN)
    #define BIPO_STATUS_LED LED_BUILTIN
  #else
    #define BIPO_STATUS_LED -1
  #endif
  static constexpr BoardProfile ACTIVE_BOARD = {
      BOARD_NAME, SD_BUS_SPI,
      21, 7, 8, 9, 40000000U,
      -1, -1, 10, 40, 39,
      15, 17, 18, 16, 14, 12, 11, 48,
      38, 47, 13,
      BIPO_STATUS_LED, false,
      true, 42, 41, 16000U, 1024U, 3
  };
#endif

#if BOARD_HAS_MICROPHONE
  #include "ESP_I2S.h"
  #define AUDIO_PORT             82
  #define AUDIO_MAX_CLIENTS      MAX_CLIENTS
  #define AUDIO_SAMPLE_RATE      ACTIVE_BOARD.audioSampleRate
  #define AUDIO_CHUNK_BYTES      ACTIVE_BOARD.audioChunkBytes
  #define AUDIO_GAIN             ACTIVE_BOARD.audioGain
  #define NOISE_RMS_THRESHOLD          AUDIO_RMS_THRESHOLD
  #define NOISE_TRIGGER_COOLDOWN_MS    AUDIO_TRIGGER_COOLDOWN_MS
  #define NOISE_MAX_DAILY_TRIGGERS     AUDIO_MAX_EVENTS_PER_DAY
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
#if BOARD_HAS_MICROPHONE
volatile float g_lastAudioRms = 0.0f;
volatile uint32_t g_noiseTriggerCount = 0;
static unsigned long s_lastNoiseTriggerMs = 0;
#endif

struct TimeState {
    time_t   last_epoch            = 0;
    time_t   sync_epoch            = 0;
    uint32_t reboots_since_sync    = 0;
    uint32_t total_boots           = 0;
    char     last_boot_reason[24]  = "unknown";
    uint8_t  audio_event_count     = 0;
    uint8_t  audio_event_head      = 0;
    int64_t  audio_event_epochs[AUDIO_MAX_EVENTS_PER_DAY] = {};
    uint8_t  visual_event_count    = 0;
    uint8_t  visual_event_head     = 0;
    int64_t  visual_event_epochs[VISUAL_MAX_EVENTS_PER_DAY] = {};
};

struct PersistedAppState {
    uint32_t version;
    int64_t last_epoch;
    int64_t sync_epoch;
    uint32_t reboots_since_sync;
    uint32_t total_boots;
    char last_boot_reason[24];
    uint8_t audio_event_count;
    uint8_t audio_event_head;
    int64_t audio_event_epochs[AUDIO_MAX_EVENTS_PER_DAY];
    uint8_t visual_event_count;
    uint8_t visual_event_head;
    int64_t visual_event_epochs[VISUAL_MAX_EVENTS_PER_DAY];
};

static TimeState         g_state;
static SemaphoreHandle_t stateMutex = NULL;
static volatile unsigned long lastNvsEpochWriteMs = 0;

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

static Preferences       g_nvs;
static SemaphoreHandle_t nvsMutex     = NULL;
static bool              g_nvsReady   = false;

volatile bool ntpSynced = false;
bool     ntpSuccessSinceBoot = false;
volatile bool g_wifiOnline = false;
uint32_t bootFolderId = 0;
uint32_t snapCount = 0;
uint32_t totalSavedSnaps = 0;
uint64_t scheduledRebootMs = REBOOT_INTERVAL_MS;
unsigned long lastTimelapseQueueMs = 0;
unsigned long lastWifiCheckMs = 0;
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

#if BOARD_HAS_MICROPHONE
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
void handleHttpResolution();
bool tryRemountSD();
bool readTimeState();
bool writeTimeState(const char* boot_reason);
void persistBeforeReboot(const char* reason);
static bool savePersistedAppStateToNvs(const char* reason);
static bool saveEpochToNvs(bool force);
static bool loadEpochFromNvs(int64_t& epoch);
static void appendRebootLog(const char* hw_reason, const char* prev_self_reason);
static String readRebootLogTail(size_t maxLines);
bool initNVS();
void refreshSdSpaceCache();
uint64_t getCachedFreeMB();
void enforceRingBuffer();
bool writeSnapshotToSD(const uint8_t* buf, size_t len, SnapshotSource source);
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
static void applyPersistedOrientation();

// ==========================================
// 10. BOARD & SD HELPERS
// ==========================================
static bool mountSdHardware() {
    if (ACTIVE_BOARD.sdBus == SD_BUS_MMC_1BIT) {
#if defined(BOARD_AI_THINKER)
        return SD_MMC.begin("/sdcard", true);
#else
        return false;
#endif
    }
#if defined(BOARD_XIAO_ESP32S3_SENSE)
    SPI.begin(ACTIVE_BOARD.sdSckPin, ACTIVE_BOARD.sdMisoPin,
              ACTIVE_BOARD.sdMosiPin, ACTIVE_BOARD.sdCsPin);
    return SD.begin(ACTIVE_BOARD.sdCsPin, SPI, ACTIVE_BOARD.sdSpiHz);
#else
    return false;
#endif
}

static void unmountSdHardware() {
    if (ACTIVE_BOARD.sdBus == SD_BUS_MMC_1BIT) {
#if defined(BOARD_AI_THINKER)
        SD_MMC.end();
#endif
    } else {
#if defined(BOARD_XIAO_ESP32S3_SENSE)
        SD.end();
#endif
    }
}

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
static bool extractStateField(const char* buf, const char* key, char* out, size_t outLen) {
    size_t keyLen = strlen(key);
    const char* p = buf;
    while (*p) {
        if (strncmp(p, key, keyLen) == 0 && p[keyLen] == '=') {
            const char* valStart = p + keyLen + 1;
            const char* valEnd = strchr(valStart, '\n');
            size_t len = valEnd ? (size_t)(valEnd - valStart) : strlen(valStart);
            while (len > 0 && (valStart[len - 1] == '\r' || valStart[len - 1] == ' ' || valStart[len - 1] == '\t')) {
                len--;
            }
            if (len >= outLen) len = outLen - 1;
            memcpy(out, valStart, len);
            out[len] = '\0';
            return true;
        }
        const char* nl = strchr(p, '\n');
        if (!nl) break;
        p = nl + 1;
    }
    return false;
}

static bool parseActivityEventList(const char* content, const char* key,
                                   int64_t* epochs, uint8_t capacity,
                                   uint8_t& count, uint8_t& head) {
    char values[640];
    if (!extractStateField(content, key, values, sizeof(values))) return true;

    int64_t parsedEpochs[(AUDIO_MAX_EVENTS_PER_DAY > VISUAL_MAX_EVENTS_PER_DAY)
                             ? AUDIO_MAX_EVENTS_PER_DAY : VISUAL_MAX_EVENTS_PER_DAY] = {};
    uint8_t parsed = 0;
    char* token = values;
    while (*token) {
        char* separator = strchr(token, ',');
        if (separator) *separator = '\0';
        if (!token[0] || parsed >= capacity) return false;
        char* end = nullptr;
        long long value = strtoll(token, &end, 10);
        if (!end || *end != '\0' || value < 0) return false;
        parsedEpochs[parsed++] = (int64_t)value;
        if (!separator) break;
        if (!separator[1]) return false;
        token = separator + 1;
    }

    memcpy(epochs, parsedEpochs, (size_t)capacity * sizeof(epochs[0]));
    count = parsed;
    head = parsed % capacity;
    return true;
}

static bool formatActivityEventList(char* output, size_t outputSize,
                                    const int64_t* epochs, uint8_t count,
                                    uint8_t head, uint8_t capacity) {
    if (!output || outputSize == 0) return false;
    size_t written = 0;
    output[0] = '\0';
    for (uint8_t i = 0; i < count; i++) {
        uint8_t index = (head + capacity - count + i) % capacity;
        int n = snprintf(output + written, outputSize - written, "%s%lld",
                         i ? "," : "", (long long)epochs[index]);
        if (n < 0 || (size_t)n >= outputSize - written) return false;
        written += (size_t)n;
    }
    return true;
}

bool readTimeState() {
    if (!sdReady) return false;
    File f = SD_FS.open(STATE_FILE, FILE_READ);
    if (!f) return false;
    size_t n = f.size();
    char content[2048];
    if (n == 0 || n >= sizeof(content)) { f.close(); return false; }

    size_t r = f.readBytes(content, n);
    f.close();
    if (r != n) return false;
    content[r] = '\0';

    char v[64];
    if (extractStateField(content, "last_epoch", v, sizeof(v))) {
        g_state.last_epoch = (time_t)strtoll(v, nullptr, 10);
    }
    if (extractStateField(content, "sync_epoch", v, sizeof(v))) {
        g_state.sync_epoch = (time_t)strtoll(v, nullptr, 10);
    }
    if (extractStateField(content, "reboots_since_sync", v, sizeof(v))) {
        g_state.reboots_since_sync = (uint32_t)strtoul(v, nullptr, 10);
    }
    if (extractStateField(content, "total_boots", v, sizeof(v))) {
        g_state.total_boots = (uint32_t)strtoul(v, nullptr, 10);
    }
    if (extractStateField(content, "last_boot_reason", v, sizeof(v))) {
        strncpy(g_state.last_boot_reason, v, sizeof(g_state.last_boot_reason) - 1);
        g_state.last_boot_reason[sizeof(g_state.last_boot_reason) - 1] = '\0';
    }
    if (extractStateField(content, "last_folder", v, sizeof(v))) {
        strncpy(lastUsedFolder, v, sizeof(lastUsedFolder) - 1);
        lastUsedFolder[sizeof(lastUsedFolder) - 1] = '\0';
    }
    if (!parseActivityEventList(content, "audio_events", g_state.audio_event_epochs,
                                AUDIO_MAX_EVENTS_PER_DAY, g_state.audio_event_count,
                                g_state.audio_event_head)) {
        Serial.println("[STATE] Invalid audio quota list in SD state");
    }
    if (!parseActivityEventList(content, "visual_events", g_state.visual_event_epochs,
                                VISUAL_MAX_EVENTS_PER_DAY, g_state.visual_event_count,
                                g_state.visual_event_head)) {
        Serial.println("[STATE] Invalid visual quota list in SD state");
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

    char audioEvents[640];
    char visualEvents[640];
    bool activityListsReady =
        formatActivityEventList(audioEvents, sizeof(audioEvents),
                                g_state.audio_event_epochs, g_state.audio_event_count,
                                g_state.audio_event_head, AUDIO_MAX_EVENTS_PER_DAY) &&
        formatActivityEventList(visualEvents, sizeof(visualEvents),
                                g_state.visual_event_epochs, g_state.visual_event_count,
                                g_state.visual_event_head, VISUAL_MAX_EVENTS_PER_DAY);
    if (!activityListsReady) {
        Serial.println("[STATE] Failed to format activity quota lists");
        xSemaphoreGive(stateMutex);
        xSemaphoreGive(sdMutex);
        return false;
    }
    char buf[1600];
    int n = snprintf(buf, sizeof(buf),
        "last_epoch=%lld\n"
        "last_iso=%s\n"
        "sync_epoch=%lld\n"
        "reboots_since_sync=%lu\n"
        "total_boots=%lu\n"
        "last_boot_reason=%s\n"
        "last_folder=%s\n"
        "audio_events=%s\n"
        "visual_events=%s\n",
        (long long)now_epoch, iso,
        (long long)g_state.sync_epoch,
        (unsigned long)g_state.reboots_since_sync,
        (unsigned long)g_state.total_boots,
        boot_reason ? boot_reason : "unknown",
        lastUsedFolder,
        audioEvents, visualEvents);

    char tmp[48];
    snprintf(tmp, sizeof(tmp), "%s.tmp", STATE_FILE);

    if (n <= 0 || (size_t)n >= sizeof(buf)) {
        Serial.println("[STATE] SD state serialization exceeded buffer");
        xSemaphoreGive(stateMutex);
        xSemaphoreGive(sdMutex);
        return false;
    }

    File f = SD_FS.open(tmp, FILE_WRITE);
    bool ok = false;
    if (f) {
        size_t w = f.write((const uint8_t*)buf, (size_t)n);
        f.close();
        ok = (w == (size_t)n) && SD_FS.rename(tmp, STATE_FILE);
        if (!ok) SD_FS.remove(tmp);
    }
    if (ok) {
        g_state.last_epoch = now_epoch;
        if (boot_reason && boot_reason[0]) {
            strncpy(g_state.last_boot_reason, boot_reason,
                    sizeof(g_state.last_boot_reason) - 1);
            g_state.last_boot_reason[sizeof(g_state.last_boot_reason) - 1] = '\0';
        }
    }
    xSemaphoreGive(stateMutex);
    xSemaphoreGive(sdMutex);
    return ok;
}

void persistBeforeReboot(const char* reason) {
    bool epochSaved = saveEpochToNvs(true);
    bool nvsSaved = savePersistedAppStateToNvs(reason);
    bool sdSaved = sdReady && writeTimeState(reason);
    if (!epochSaved || (!nvsSaved && !sdSaved)) {
        Serial.println("[STATE] One or more state saves failed before reboot");
    }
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
        "ts=%s boot=%lu hw_reset=%s prev_reason=%s last_epoch=%lld\n",
        ts,
        (unsigned long)g_state.total_boots,
        hw_reason ? hw_reason : "unknown",
        (prev_self_reason && prev_self_reason[0]) ? prev_self_reason : "none",
        (long long)g_state.last_epoch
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
// 12. NVS CREDENTIAL MANAGEMENT
// ==========================================
bool initNVS() {
    if (g_nvsReady) return true;
    if (!g_nvs.begin(APP_NVS_NAMESPACE, false)) {
        Serial.println("[NVS] Failed to open namespace");
        return false;
    }
    g_nvsReady = true;
    return true;
}

static bool loadPersistedAppStateFromNvs() {
    if (!initNVS() || !nvsMutex ||
        xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        Serial.println("[NVS] Unable to lock state for restore");
        return false;
    }

    PersistedAppState stored = {};
    size_t stateLength = g_nvs.getBytesLength(APP_NVS_KEY_PERSISTED_STATE);
    size_t bytesRead = 0;
    if (stateLength == sizeof(stored)) {
        bytesRead = g_nvs.getBytes(APP_NVS_KEY_PERSISTED_STATE, &stored, sizeof(stored));
    }
    xSemaphoreGive(nvsMutex);

    if (bytesRead != sizeof(stored) || stored.version != APP_NVS_STATE_VERSION ||
        stored.audio_event_count > AUDIO_MAX_EVENTS_PER_DAY ||
        stored.audio_event_head >= AUDIO_MAX_EVENTS_PER_DAY ||
        stored.visual_event_count > VISUAL_MAX_EVENTS_PER_DAY ||
        stored.visual_event_head >= VISUAL_MAX_EVENTS_PER_DAY) {
        if (stateLength != 0) {
            Serial.println("[NVS] Persisted state missing, incompatible, or invalid");
        }
        return false;
    }

    g_state.last_epoch = stored.last_epoch;
    g_state.sync_epoch = stored.sync_epoch;
    g_state.reboots_since_sync = stored.reboots_since_sync;
    g_state.total_boots = stored.total_boots;
    memcpy(g_state.last_boot_reason, stored.last_boot_reason,
           sizeof(g_state.last_boot_reason));
    g_state.last_boot_reason[sizeof(g_state.last_boot_reason) - 1] = '\0';
    g_state.audio_event_count = stored.audio_event_count;
    g_state.audio_event_head = stored.audio_event_head;
    memcpy(g_state.audio_event_epochs, stored.audio_event_epochs,
           sizeof(g_state.audio_event_epochs));
    g_state.visual_event_count = stored.visual_event_count;
    g_state.visual_event_head = stored.visual_event_head;
    memcpy(g_state.visual_event_epochs, stored.visual_event_epochs,
           sizeof(g_state.visual_event_epochs));
    Serial.printf("[NVS] Restored state: boots=%lu last_epoch=%lld\n",
                  (unsigned long)g_state.total_boots, (long long)g_state.last_epoch);
    return true;
}

static bool loadEpochFromNvs(int64_t& epoch) {
    if (!initNVS() || !nvsMutex ||
        xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        Serial.println("[NVS] Unable to lock epoch for restore");
        return false;
    }

    bool found = g_nvs.isKey(APP_NVS_KEY_EPOCH);
    if (found) epoch = g_nvs.getLong64(APP_NVS_KEY_EPOCH, 0);
    xSemaphoreGive(nvsMutex);
    return found && epoch > 0;
}

static bool savePersistedAppStateToNvs(const char* reason) {
    if (!initNVS() || !nvsMutex ||
        xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        Serial.println("[NVS] Unable to lock state for save");
        return false;
    }

    if (!stateMutex || xSemaphoreTake(stateMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        xSemaphoreGive(nvsMutex);
        Serial.println("[NVS] Unable to snapshot runtime state");
        return false;
    }

    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        g_state.last_epoch = (int64_t)time(nullptr);
    }
    if (reason && reason[0]) {
        strncpy(g_state.last_boot_reason, reason, sizeof(g_state.last_boot_reason) - 1);
        g_state.last_boot_reason[sizeof(g_state.last_boot_reason) - 1] = '\0';
    }

    PersistedAppState snapshot = {};
    snapshot.version = APP_NVS_STATE_VERSION;
    snapshot.last_epoch = g_state.last_epoch;
    snapshot.sync_epoch = g_state.sync_epoch;
    snapshot.reboots_since_sync = g_state.reboots_since_sync;
    snapshot.total_boots = g_state.total_boots;
    memcpy(snapshot.last_boot_reason, g_state.last_boot_reason,
           sizeof(snapshot.last_boot_reason));
    snapshot.audio_event_count = g_state.audio_event_count;
    snapshot.audio_event_head = g_state.audio_event_head;
    memcpy(snapshot.audio_event_epochs, g_state.audio_event_epochs,
           sizeof(snapshot.audio_event_epochs));
    snapshot.visual_event_count = g_state.visual_event_count;
    snapshot.visual_event_head = g_state.visual_event_head;
    memcpy(snapshot.visual_event_epochs, g_state.visual_event_epochs,
           sizeof(snapshot.visual_event_epochs));
    xSemaphoreGive(stateMutex);

    size_t bytesWritten = g_nvs.putBytes(APP_NVS_KEY_PERSISTED_STATE,
                                         &snapshot, sizeof(snapshot));
    xSemaphoreGive(nvsMutex);
    if (bytesWritten != sizeof(snapshot)) {
        Serial.printf("[NVS] State save failed (%u/%u bytes)\n",
                      (unsigned)bytesWritten, (unsigned)sizeof(snapshot));
        return false;
    }

    Serial.printf("[NVS] State checkpoint saved (%s)\n",
                  (reason && reason[0]) ? reason : "checkpoint");
    return true;
}

static int64_t getSystemEpoch() {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo, 5) || timeinfo.tm_year <= (2024 - 1900)) return 0;
    return (int64_t)time(nullptr);
}

static int64_t getValidEpochNow() {
    return ntpSynced ? getSystemEpoch() : 0;
}

static bool saveEpochToNvs(bool force) {
    if (!initNVS() || !nvsMutex) {
        Serial.println("[NVS] Unable to save epoch: NVS unavailable");
        return false;
    }

    int64_t epoch = getSystemEpoch();
    if (epoch <= 0) {
        if (!force) lastNvsEpochWriteMs = millis();
        return false;
    }

    if (xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        Serial.println("[NVS] Unable to lock epoch for save");
        return false;
    }
    unsigned long nowMs = millis();
    if (!force && lastNvsEpochWriteMs != 0 &&
        (unsigned long)(nowMs - lastNvsEpochWriteMs) < NVS_EPOCH_CHECKPOINT_MS) {
        xSemaphoreGive(nvsMutex);
        return true;
    }

    size_t written = g_nvs.putLong64(APP_NVS_KEY_EPOCH, epoch);
    lastNvsEpochWriteMs = millis();
    xSemaphoreGive(nvsMutex);
    if (written != sizeof(epoch)) {
        Serial.printf("[NVS] Epoch save failed (%u/%u bytes)\n",
                      (unsigned)written, (unsigned)sizeof(epoch));
        return false;
    }
    return true;
}

static uint8_t countRecentActivityEvents(const int64_t* epochs, uint8_t count,
                                         uint8_t head, uint8_t capacity,
                                         int64_t nowEpoch) {
    if (nowEpoch <= 0) return count;

    uint8_t recent = 0;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t index = (head + capacity - count + i) % capacity;
        int64_t eventEpoch = epochs[index];
        if (eventEpoch <= 0 || eventEpoch > nowEpoch ||
            nowEpoch - eventEpoch < ACTIVITY_QUOTA_WINDOW_SECONDS) {
            recent++;
        }
    }
    return recent;
}

static bool recordActivityEvent(int64_t* epochs, uint8_t& head, uint8_t& count,
                                uint8_t capacity, const char* label) {
    if (!stateMutex || xSemaphoreTake(stateMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
        Serial.printf("[%s] Unable to lock quota state\n", label);
        return false;
    }

    epochs[head] = getValidEpochNow();
    head = (head + 1) % capacity;
    if (count < capacity) count++;
    xSemaphoreGive(stateMutex);

    if (!savePersistedAppStateToNvs(nullptr)) {
        Serial.printf("[%s] Quota event is only held in RAM; NVS save failed\n", label);
    }
    return true;
}

static uint8_t countRecentActivityEventsLocked(const int64_t* epochs,
                                              const uint8_t& count,
                                              const uint8_t& head,
                                              uint8_t capacity,
                                              int64_t nowEpoch,
                                              const char* label) {
    if (!stateMutex || xSemaphoreTake(stateMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        Serial.printf("[%s] Unable to lock quota state; enforcing quota conservatively\n",
                      label);
        return capacity;
    }
    uint8_t recent = countRecentActivityEvents(epochs, count, head, capacity, nowEpoch);
    xSemaphoreGive(stateMutex);
    return recent;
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
    Serial.printf("[BOOT] Boot #%lu\n", (unsigned long)g_state.total_boots);
    if (g_state.last_boot_reason[0] != '\0') {
        Serial.printf("[BOOT] Previous boot reason (self-recorded): %s\n",
                      g_state.last_boot_reason);
    }
    Serial.println("----------------------------------------");
}

static void copyStringSafe(const String& src, char* dst, size_t dstLen, bool requireNonEmpty) {
    if (!dst || dstLen == 0) return;
    if ((!requireNonEmpty || src.length() > 0) && src.length() < dstLen) {
        strncpy(dst, src.c_str(), dstLen - 1);
        dst[dstLen - 1] = '\0';
    } else {
        dst[0] = '\0';
    }
}

static bool loadStoredWiFiProfiles(char* ssid1, size_t ssid1_len,
                                   char* pass1, size_t pass1_len,
                                   char* ssid2, size_t ssid2_len,
                                   char* pass2, size_t pass2_len) {
    if (!initNVS()) return false;
    if (!nvsMutex || xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;

    String s1 = g_nvs.getString(APP_NVS_KEY_SSID1, "");
    String p1 = g_nvs.getString(APP_NVS_KEY_PASS1, "");
    String s2 = g_nvs.getString(APP_NVS_KEY_SSID2, "");
    String p2 = g_nvs.getString(APP_NVS_KEY_PASS2, "");

    xSemaphoreGive(nvsMutex);

    copyStringSafe(s1, ssid1, ssid1_len, true);
    copyStringSafe(p1, pass1, pass1_len, false);
    copyStringSafe(s2, ssid2, ssid2_len, true);
    copyStringSafe(p2, pass2, pass2_len, false);

    return (ssid1[0] != '\0' || ssid2[0] != '\0');
}

static bool writeOrClearWifiSlot(const char* ssidKey, const char* passKey,
                                 const char* label, const char* ssid, const char* pass) {
    if (ssid && ssid[0]) {
        const char* password = pass ? pass : "";
        size_t ssidLength = strlen(ssid);
        if (g_nvs.putString(ssidKey, ssid) != ssidLength) {
            Serial.printf("[NVS] Failed to save %s Wi-Fi SSID\n", label);
            return false;
        }

        bool passwordSaved = false;
        if (password[0]) {
            passwordSaved = g_nvs.putString(passKey, password) == strlen(password);
        } else {
            passwordSaved = !g_nvs.isKey(passKey) || g_nvs.remove(passKey);
        }
        if (!passwordSaved) {
            Serial.printf("[NVS] Failed to save %s Wi-Fi password\n", label);
            return false;
        }
        Serial.printf("[NVS] Saved %s Wi-Fi (SSID=\"%s\")\n", label, ssid);
        return true;
    } else {
        bool ssidRemoved = !g_nvs.isKey(ssidKey) || g_nvs.remove(ssidKey);
        bool passRemoved = !g_nvs.isKey(passKey) || g_nvs.remove(passKey);
        if (!ssidRemoved || !passRemoved) {
            Serial.printf("[NVS] Failed to clear %s Wi-Fi profile\n", label);
            return false;
        }
        Serial.printf("[NVS] Cleared %s Wi-Fi profile\n", label);
        return true;
    }
}

static bool saveStoredWiFiProfiles(const char* ssid1, const char* pass1,
                                   const char* ssid2, const char* pass2) {
    if (!initNVS()) return false;
    if (!nvsMutex || xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(200)) != pdTRUE) return false;

    bool primaryOk = writeOrClearWifiSlot(APP_NVS_KEY_SSID1, APP_NVS_KEY_PASS1,
                                          "primary", ssid1, pass1);
    bool secondaryOk = writeOrClearWifiSlot(APP_NVS_KEY_SSID2, APP_NVS_KEY_PASS2,
                                            "secondary", ssid2, pass2);

    xSemaphoreGive(nvsMutex);
    return primaryOk && secondaryOk;
}

// ==========================================
// 13. NTP SYNC & NETWORK SERVICES
// ==========================================
static bool s_netServicesStarted = false;

static void stopAllStreamClients() {
    for (int i = 0; i < MAX_CLIENTS; i++) {
        if (activeClients[i]) {
            activeClients[i].stop();
        }
    }
#if BOARD_HAS_MICROPHONE
    for (int i = 0; i < AUDIO_MAX_CLIENTS; i++) {
        if (audioClients[i]) {
            audioClients[i].stop();
        }
    }
#endif
}

static void setNetworkServicesActive(bool active) {
    if (active) {
        if (!s_netServicesStarted) {
            httpServer.begin();
            streamServer.begin();
#if BOARD_HAS_MICROPHONE
            audioServer.begin();
#endif
            s_netServicesStarted = true;
            Serial.println("[NET] HTTP, MJPEG, and audio servers started");
        }
    } else {
        stopAllStreamClients();
        if (s_netServicesStarted) {
#if BOARD_HAS_MICROPHONE
            audioServer.stop();
#endif
            streamServer.stop();
            httpServer.stop();
            s_netServicesStarted = false;
            Serial.println("[NET] HTTP, MJPEG, and audio servers stopped");
        }
    }
}

static void handleVerifiedNtpSync(const struct tm& timeinfo) {
    ntpSynced = true;
    ntpSuccessSinceBoot = true;
    int64_t syncEpoch = (int64_t)time(nullptr);
    if (stateMutex && xSemaphoreTake(stateMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        g_state.sync_epoch = syncEpoch;
        g_state.last_epoch = syncEpoch;
        g_state.reboots_since_sync = 0;
        for (uint8_t i = 0; i < g_state.audio_event_count; i++) {
            uint8_t index = (g_state.audio_event_head + AUDIO_MAX_EVENTS_PER_DAY -
                             g_state.audio_event_count + i) % AUDIO_MAX_EVENTS_PER_DAY;
            if (g_state.audio_event_epochs[index] == 0) {
                g_state.audio_event_epochs[index] = syncEpoch;
            }
        }
        for (uint8_t i = 0; i < g_state.visual_event_count; i++) {
            uint8_t index = (g_state.visual_event_head + VISUAL_MAX_EVENTS_PER_DAY -
                             g_state.visual_event_count + i) % VISUAL_MAX_EVENTS_PER_DAY;
            if (g_state.visual_event_epochs[index] == 0) {
                g_state.visual_event_epochs[index] = syncEpoch;
            }
        }
        xSemaphoreGive(stateMutex);
    } else {
        Serial.println("[NTP] Unable to lock runtime state after sync");
    }
    lastNtpRefreshMs = millis();

    saveEpochToNvs(true);
    savePersistedAppStateToNvs(nullptr);

    char timeStr[32];
    strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S %Z", &timeinfo);
    Serial.printf("[NTP] Synced! Local time: %s\n", timeStr);
}

void triggerNtpSync(bool waitBriefly) {
    if (WiFi.status() != WL_CONNECTED) return;
    Serial.printf("[NTP] Requesting time from %s / %s...\n", NTP_PRIMARY, NTP_SECONDARY);
    configTzTime(TZ_INFO, NTP_PRIMARY, NTP_SECONDARY);

    // Periodic refresh: configTzTime() is a no-op on an already-configured
    // SNTP client, so without a restart the servers are never re-contacted
    // and any clock drift goes uncorrected.
    if (!waitBriefly && ntpSynced) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        esp_sntp_restart();
#else
        sntp_restart();
#endif
    }

    if (waitBriefly) {
        struct tm timeinfo;
        for (int i = 0; i < 8; i++) {
            esp_task_wdt_reset();
            if (getLocalTime(&timeinfo, 500) && timeinfo.tm_year > (2024 - 1900)) {
                handleVerifiedNtpSync(timeinfo);
                return;
            }
        }
        Serial.println("[NTP] Still waiting (will retry in background)");
    }
}

void markNtpSuccessFromBackground() {
    if (WiFi.status() != WL_CONNECTED || ntpSynced) return;

    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        handleVerifiedNtpSync(timeinfo);
        Serial.printf("[NTP] Background sync detected, epoch=%lld\n",
                      (long long)g_state.sync_epoch);
    }
}

// ==========================================
// 14. HTTP HANDLERS
// ==========================================

void handleHttpRoot() {
    String ip = WiFi.localIP().toString();
    String streamUrl = "http://" + ip + ":" + String(STREAM_PORT) + "/";
    String html =
        "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Bipod-Cam</title></head><body>"
        "<h3>Bipod-Cam (" BOARD_NAME ")</h3>"
        "<p><a href='/jpg'>/jpg</a> | <a href='/trigger'>/trigger</a> | "
        "<a href='/status'>/status</a> | <a href='/reboots'>/reboots</a> | "
        "<a href='" + streamUrl + "'>:" + String(STREAM_PORT) + " (MJPEG)</a></p>"

        "<p>SD: <button onclick=\"act('/eject')\">Safe Eject</button> "
        "<button onclick=\"act('/remount')\">Remount</button></p>"

        "<p><label><input id='hmirror' type='checkbox'> Mirror horizontally</label> "
        "<label><input id='vflip' type='checkbox'> Flip vertically</label> "
        "<button onclick='saveOrientation()'>Apply</button></p>"

        "<p>Resolution: <select id='resSelect'></select> "
        "<button onclick='saveResolution()'>Apply &amp; Reboot</button></p>"

        "<form onsubmit='saveWifi(event)'>"
        "<p>SSID 1: <input id='ssid1' name='ssid1'> "
        "Pass 1: <input id='pass1' name='pass1' type='password' placeholder='(unchanged)'></p>"
        "<p>SSID 2: <input id='ssid2' name='ssid2'> "
        "Pass 2: <input id='pass2' name='pass2' type='password' placeholder='(unchanged)'></p>"
        "<button type='submit'>Save and Reboot</button>"
        "</form>"

        "<pre id='msg'></pre>"
        "<img src='" + streamUrl + "' alt='Live Stream' style='max-width:100%'>"

        "<script>"
        "const msg = document.getElementById('msg');"
        "const show = (t, err) => { msg.textContent = t; msg.style.color = err ? 'crimson' : ''; };"
        "async function act(u){"
        "  show('working...');"
        "  try{ const r = await fetch(u); show(JSON.stringify(await r.json()), !r.ok); }"
        "  catch(e){ show('error: ' + e, true); }"
        "}"
        "async function saveOrientation(){"
        "  const fd = new FormData();"
        "  fd.append('hmirror', hmirror.checked ? '1' : '0');"
        "  fd.append('vflip', vflip.checked ? '1' : '0');"
        "  show('applying...');"
        "  try{ const r = await fetch('/orientation', {method:'POST', body:fd}); show('Orientation saved: ' + JSON.stringify(await r.json()), !r.ok); }"
        "  catch(e){ show('error: ' + e, true); }"
        "}"
        "async function saveWifi(e){"
        "  e.preventDefault();"
        "  if(!confirm('Save new Wi-Fi configuration and reboot?')) return;"
        "  const fd = new FormData(e.target);"
        "  show('saving and rebooting...');"
        "  try{"
        "    const r = await fetch('/wifi', {method:'POST', body:fd});"
        "    const body = await r.json();"
        "    if(!r.ok) throw new Error(body.error || 'Request failed');"
        "    show('Saved. Rebooting. Reconnect in ~10 seconds.');"
        "  }catch(e){"
        "    if(e instanceof TypeError) show('connection lost; if the device is rebooting, reconnect in ~10 seconds.');"
        "    else show('error: ' + e.message, true);"
        "  }"
        "}"
        "async function saveResolution(){"
        "  const val = resolutionSelect.value;"
        "  if(!val){ show('No camera resolutions are available.', true); return; }"
        "  if(!confirm('Change resolution and reboot (res_change)?')) return;"
        "  const fd = new FormData();"
        "  fd.append('framesize', val);"
        "  show('saving resolution and rebooting...');"
        "  try{"
        "    const r = await fetch('/resolution', {method:'POST', body:fd});"
        "    if(!r.ok){ const body = await r.json(); throw new Error(body.error || 'Request failed'); }"
        "    show('Rebooting (res_change). Reconnect in ~10 seconds.');"
        "  }"
        "  catch(e){"
        "    if(e instanceof TypeError) show('connection lost; if the device is rebooting, reconnect in ~10 seconds.');"
        "    else show('error: ' + e.message, true);"
        "  }"
        "}"
        "const resolutionSelect = document.getElementById('resSelect');"
        "(async()=>{"
        "  try{"
        "    const [w, o, r] = await Promise.all(["
        "      fetch('/wifi').then(x=>x.json()),"
        "      fetch('/orientation').then(x=>x.json()),"
        "      fetch('/resolution').then(x=>x.json())"
        "    ]);"
        "    ssid1.value = w.primary?.ssid || ''; ssid2.value = w.secondary?.ssid || '';"
        "    hmirror.checked = !!o.hmirror; vflip.checked = !!o.vflip;"
        "    resolutionSelect.replaceChildren(...(r.options || []).map(opt => {"
        "      const option = document.createElement('option');"
        "      option.value = String(opt.value); option.textContent = opt.label;"
        "      return option;"
        "    }));"
        "    if(r.current !== undefined) resolutionSelect.value = String(r.current);"
        "    if(!resolutionSelect.value) throw new Error('Current resolution is not in the available options');"
        "  }catch(e){ show('error loading settings: ' + e, true); }"
        "})();"
        "</script></body></html>";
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

static bool formatJsonString(const char* value, char* output, size_t outputSize) {
    if (!value || !output || outputSize < 3) return false;

    size_t written = 0;
    output[written++] = '"';
    for (const unsigned char* p = (const unsigned char*)value; *p; p++) {
        const char* escaped = nullptr;
        size_t escapedLength = 0;
        char unicodeEscape[7];
        switch (*p) {
            case '"':  escaped = "\\\""; escapedLength = 2; break;
            case '\\': escaped = "\\\\"; escapedLength = 2; break;
            case '\b': escaped = "\\b";  escapedLength = 2; break;
            case '\f': escaped = "\\f";  escapedLength = 2; break;
            case '\n': escaped = "\\n";  escapedLength = 2; break;
            case '\r': escaped = "\\r";  escapedLength = 2; break;
            case '\t': escaped = "\\t";  escapedLength = 2; break;
            default:
                if (*p < 0x20) {
                    snprintf(unicodeEscape, sizeof(unicodeEscape), "\\u%04x", *p);
                    escaped = unicodeEscape;
                    escapedLength = 6;
                } else {
                    if (written + 3 > outputSize) return false;
                    output[written++] = (char)*p;
                    continue;
                }
        }

        if (written + escapedLength + 2 > outputSize) return false;
        memcpy(output + written, escaped, escapedLength);
        written += escapedLength;
    }

    output[written++] = '"';
    output[written] = '\0';
    return true;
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

    char _s1[64] = {0}, _p1[128] = {0};
    char _s2[64] = {0}, _p2[128] = {0};
    loadStoredWiFiProfiles(_s1, sizeof(_s1), _p1, sizeof(_p1),
                           _s2, sizeof(_s2), _p2, sizeof(_p2));
    char jsonSsid1[64 * 6 + 3];
    char jsonSsid2[64 * 6 + 3];
    if (!formatJsonString(_s1, jsonSsid1, sizeof(jsonSsid1)) ||
        !formatJsonString(_s2, jsonSsid2, sizeof(jsonSsid2))) {
        httpServer.send(500, "application/json", "{\"error\":\"SSID encoding failed\"}");
        return;
    }

    uint64_t uptimeSec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
    char json[1800];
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
        "\"wifi_primary_ssid\":%s,\"wifi_primary_password_set\":%s,"
        "\"wifi_secondary_ssid\":%s,\"wifi_secondary_password_set\":%s"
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
        jsonSsid1, _p1[0] ? "true" : "false",
        jsonSsid2, _p2[0] ? "true" : "false");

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
                unmountSdHardware();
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

static bool applyWifiProfileArg(const char* ssidArg, const char* passArg,
                                char* ssidBuf, size_t ssidBufLen,
                                char* passBuf, size_t passBufLen,
                                const char*& errMsg, bool& changed) {
    if (httpServer.hasArg(ssidArg)) {
        String s = httpServer.arg(ssidArg);
        s.trim();
        if (s.length() >= ssidBufLen) {
            errMsg = ssidArg;
            return false;
        }
        strncpy(ssidBuf, s.c_str(), ssidBufLen - 1);
        ssidBuf[ssidBufLen - 1] = '\0';
        if (ssidBuf[0] == '\0') passBuf[0] = '\0';
        changed = true;
    }
    if (httpServer.hasArg(passArg)) {
        String p = httpServer.arg(passArg);
        if (p.length() >= passBufLen) {
            errMsg = passArg;
            return false;
        }
        if (p.length() > 0) {
            strncpy(passBuf, p.c_str(), passBufLen - 1);
            passBuf[passBufLen - 1] = '\0';
            changed = true;
        }
    }
    return true;
}

void handleHttpWifi() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    if (httpServer.method() == HTTP_GET) {
        char ssid1[64] = {0}, pass1[128] = {0};
        char ssid2[64] = {0}, pass2[128] = {0};
        loadStoredWiFiProfiles(ssid1, sizeof(ssid1), pass1, sizeof(pass1),
                               ssid2, sizeof(ssid2), pass2, sizeof(pass2));

        char jsonSsid1[64 * 6 + 3];
        char jsonSsid2[64 * 6 + 3];
        if (!formatJsonString(ssid1, jsonSsid1, sizeof(jsonSsid1)) ||
            !formatJsonString(ssid2, jsonSsid2, sizeof(jsonSsid2))) {
            httpServer.send(500, "application/json", "{\"error\":\"SSID encoding failed\"}");
            return;
        }

        char json[900];
        snprintf(json, sizeof(json),
            "{"
            "\"primary\":{\"ssid\":%s,\"password_set\":%s},"
            "\"secondary\":{\"ssid\":%s,\"password_set\":%s}"
            "}",
            jsonSsid1, pass1[0] ? "true" : "false",
            jsonSsid2, pass2[0] ? "true" : "false");
        httpServer.send(200, "application/json", json);
        return;
    }

    if (httpServer.method() == HTTP_POST) {
        char newSsid1[64] = {0}, newPass1[128] = {0};
        char newSsid2[64] = {0}, newPass2[128] = {0};

        loadStoredWiFiProfiles(newSsid1, sizeof(newSsid1), newPass1, sizeof(newPass1),
                               newSsid2, sizeof(newSsid2), newPass2, sizeof(newPass2));

        bool changed = false;
        const char* badField = nullptr;

        if (!applyWifiProfileArg("ssid1", "pass1", newSsid1, sizeof(newSsid1),
                                 newPass1, sizeof(newPass1), badField, changed) ||
            !applyWifiProfileArg("ssid2", "pass2", newSsid2, sizeof(newSsid2),
                                 newPass2, sizeof(newPass2), badField, changed)) {
            char errJson[96];
            snprintf(errJson, sizeof(errJson), "{\"error\":\"%s too long\"}", badField);
            httpServer.send(400, "application/json", errJson);
            return;
        }

        if (!changed) {
            httpServer.send(400, "application/json", "{\"error\":\"no changes\"}");
            return;
        }

        if (!newSsid1[0] && !newSsid2[0]) {
            httpServer.send(400, "application/json",
                            "{\"error\":\"at least one Wi-Fi profile must remain\"}");
            return;
        }

        if (!saveStoredWiFiProfiles(newSsid1, newPass1, newSsid2, newPass2)) {
            httpServer.send(500, "application/json", "{\"error\":\"failed to save\"}");
            return;
        }

        Serial.println("[WIFI] Profiles updated via web, rebooting in 2s");
        httpServer.send(200, "application/json", "{\"saved\":true,\"rebooting\":true}");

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
        bool hm = g_nvsReady && g_nvs.getBool(APP_NVS_KEY_HMIRROR, false);
        bool vf = g_nvsReady && g_nvs.getBool(APP_NVS_KEY_VFLIP, false);
        char json[96];
        snprintf(json, sizeof(json),
                 "{\"hmirror\":%s,\"vflip\":%s}",
                 hm ? "true" : "false", vf ? "true" : "false");
        httpServer.send(200, "application/json", json);
        return;
    }

    if (httpServer.method() == HTTP_POST) {
        if (!initNVS()) {
            httpServer.send(500, "application/json", "{\"error\":\"NVS unavailable\"}");
            return;
        }
        bool hm = httpServer.hasArg("hmirror") && httpServer.arg("hmirror") == "1";
        bool vf = httpServer.hasArg("vflip") && httpServer.arg("vflip") == "1";
        g_nvs.putBool(APP_NVS_KEY_HMIRROR, hm);
        g_nvs.putBool(APP_NVS_KEY_VFLIP, vf);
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

struct SupportedFramesize {
    framesize_t size;
    const char* label;
};

static const SupportedFramesize SUPPORTED_FRAMESIZES[] = {
    { FRAMESIZE_QVGA,  "QVGA (320x240)" },
    { FRAMESIZE_VGA,   "VGA (640x480)" },
    { FRAMESIZE_SVGA,  "SVGA (800x600)" },
    { FRAMESIZE_XGA,   "XGA (1024x768)" },
    { FRAMESIZE_HD,    "HD (1280x720)" },
    { FRAMESIZE_SXGA,  "SXGA (1280x1024)" },
    { FRAMESIZE_UXGA,  "UXGA (1600x1200)" }
};
static constexpr size_t SUPPORTED_FRAMESIZE_COUNT =
    sizeof(SUPPORTED_FRAMESIZES) / sizeof(SUPPORTED_FRAMESIZES[0]);

static bool isSupportedFramesize(int val) {
    for (size_t i = 0; i < SUPPORTED_FRAMESIZE_COUNT; i++) {
        if ((int)SUPPORTED_FRAMESIZES[i].size == val) return true;
    }
    return false;
}

static const char* framesizeLabel(framesize_t fs) {
    for (size_t i = 0; i < SUPPORTED_FRAMESIZE_COUNT; i++) {
        if (SUPPORTED_FRAMESIZES[i].size == fs) return SUPPORTED_FRAMESIZES[i].label;
    }
    return "Custom";
}

static framesize_t getActiveFramesize() {
    framesize_t defFs = (framesize_t)CAM_FRAMESIZE;
    if (!initNVS()) return defFs;
    int stored = g_nvs.getInt(APP_NVS_KEY_FRAMESIZE, (int)defFs);
    return isSupportedFramesize(stored) ? (framesize_t)stored : defFs;
}

void handleHttpResolution() {
    httpServer.sendHeader("Access-Control-Allow-Origin", "*");

    if (httpServer.method() == HTTP_GET) {
        framesize_t cur = getActiveFramesize();
        String json = "{\"current\":" + String((int)cur) +
                      ",\"label\":\"" + String(framesizeLabel(cur)) + "\",\"options\":[";
        for (size_t i = 0; i < SUPPORTED_FRAMESIZE_COUNT; i++) {
            if (i > 0) json += ",";
            json += "{\"value\":" + String((int)SUPPORTED_FRAMESIZES[i].size) +
                    ",\"label\":\"" + String(SUPPORTED_FRAMESIZES[i].label) + "\"}";
        }
        json += "]}";
        httpServer.send(200, "application/json", json);
        return;
    }

    if (httpServer.method() == HTTP_POST) {
        if (!httpServer.hasArg("framesize")) {
            httpServer.send(400, "application/json", "{\"error\":\"missing framesize\"}");
            return;
        }
        int requested = httpServer.arg("framesize").toInt();
        if (!isSupportedFramesize(requested)) {
            httpServer.send(400, "application/json", "{\"error\":\"unsupported framesize\"}");
            return;
        }
        if (!initNVS()) {
            httpServer.send(500, "application/json", "{\"error\":\"NVS unavailable\"}");
            return;
        }

        g_nvs.putInt(APP_NVS_KEY_FRAMESIZE, requested);
        Serial.printf("[CAM] Resolution saved (%s), rebooting with reason res_change\n",
                      framesizeLabel((framesize_t)requested));
        httpServer.send(200, "application/json",
                        "{\"saved\":true,\"rebooting\":true,\"reason\":\"res_change\"}");

        delay(400);
        persistBeforeReboot("res_change");
        delay(400);
        ESP.restart();
        return;
    }

    httpServer.send(405, "text/plain", "Method not allowed");
}

// ==========================================
// 15. SD INIT, RING BUFFER, SNAPSHOT
// ==========================================
bool initSD() {
    if (!mountSdHardware()) {
        Serial.printf("[SD] %s mount failed\n", ACTIVE_BOARD.name);
        return false;
    }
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
            f.close();
            toDelete.push_back(fPath);
            f = dir.openNextFile();
        }
        dir.close();
        bool madeProgress = false;
        for (const auto& p : toDelete) {
            if (SD_FS.remove(p)) {
                madeProgress = true;
            } else {
                Serial.printf("[SD] Failed to remove during purge: %s\n", p.c_str());
            }
            vTaskDelay(1);
        }
        if (SD_FS.rmdir(oldestDir)) {
            madeProgress = true;
        } else {
            Serial.printf("[SD] Failed to remove purged folder: %s\n", oldestDir.c_str());
        }
        refreshSdSpaceCache();
        freeMB = getCachedFreeMB();
        if (!madeProgress) {
            Serial.println("[SD] Ring-buffer purge made no progress");
            return;
        }
    }
}

static bool ensureSnapshotDir(const char* dirPath) {
    if (SD_FS.exists(dirPath)) return true;
    if (!SD_FS.mkdir(dirPath)) {
        Serial.printf("[SD] mkdir failed: %s\n", dirPath);
        sdReady = false;
        return false;
    }
    return true;
}

bool writeSnapshotToSD(const uint8_t* buf,
                       size_t len,
                       SnapshotSource source) {
    if (!sdReady || !buf || len == 0) return false;

    enforceRingBuffer();

    char folderPath[40];
    char filePath[96];
    struct tm timeinfo;

    if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
        snprintf(folderPath, sizeof(folderPath), "/%04d-%02d-%02d",
                 timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday);
        if (!ensureSnapshotDir(folderPath)) return false;
        snprintf(filePath, sizeof(filePath),
                 "%s/%c_%02d-%02d-%02d_%04lu.jpg",
                 folderPath,
                 snapshotSourceCode(source),
                 timeinfo.tm_hour,
                 timeinfo.tm_min,
                 timeinfo.tm_sec,
                 (unsigned long)(millis() % 10000));
    } else {
        if (!ensureSnapshotDir("/unsynced")) return false;
        snprintf(folderPath, sizeof(folderPath), "/unsynced/boot_%05lu",
                 (unsigned long)bootFolderId);
        if (!ensureSnapshotDir(folderPath)) return false;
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
    if (!file) { Serial.printf("[SD] open failed: %s\n", tmpPath); sdReady = false; return false; }
    size_t written = file.write(buf, len);
    file.close();
    if (written != len) {
        Serial.printf("[SD] Short write\n");
        SD_FS.remove(tmpPath); sdReady = false; return false;
    }
    if (!SD_FS.rename(tmpPath, filePath)) {
        Serial.printf("[SD] Rename failed\n");
        SD_FS.remove(tmpPath); sdReady = false; return false;
    }
    g_sdUsedBytes += ((uint64_t)len + 65535ULL) & ~65535ULL;
    totalSavedSnaps++;

    Serial.printf("[SD] Saved: %s\n", filePath);
    return true;
}

bool tryRemountSD() {
    if (sdEjected) return false;
    if (sdReady) return true;
    if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    if (sdReady || sdEjected) { xSemaphoreGive(sdMutex); return sdReady; }

    unmountSdHardware();
    if (!mountSdHardware()) { xSemaphoreGive(sdMutex); return false; }

    refreshSdSpaceCache();
    if (g_sdTotalBytes < 100ULL * 1024ULL * 1024ULL) {
        unmountSdHardware();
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
// 16. CAMERA INIT
// ==========================================
static void applyPersistedOrientation() {
    if (!g_nvsReady) return;
    sensor_t* s = esp_camera_sensor_get();
    if (!s) return;
    bool hm = g_nvs.getBool(APP_NVS_KEY_HMIRROR, false);
    bool vf = g_nvs.getBool(APP_NVS_KEY_VFLIP, false);
    s->set_hmirror(s, hm ? 1 : 0);
    s->set_vflip(s, vf ? 1 : 0);
    Serial.printf("[CAM] Orientation: hmirror=%d vflip=%d\n", hm, vf);
}

bool initCamera() {
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = ACTIVE_BOARD.y2Pin;
    config.pin_d1       = ACTIVE_BOARD.y3Pin;
    config.pin_d2       = ACTIVE_BOARD.y4Pin;
    config.pin_d3       = ACTIVE_BOARD.y5Pin;
    config.pin_d4       = ACTIVE_BOARD.y6Pin;
    config.pin_d5       = ACTIVE_BOARD.y7Pin;
    config.pin_d6       = ACTIVE_BOARD.y8Pin;
    config.pin_d7       = ACTIVE_BOARD.y9Pin;
    config.pin_xclk     = ACTIVE_BOARD.xclkPin;
    config.pin_pclk     = ACTIVE_BOARD.pclkPin;
    config.pin_vsync    = ACTIVE_BOARD.vsyncPin;
    config.pin_href     = ACTIVE_BOARD.hrefPin;
    config.pin_sccb_sda = ACTIVE_BOARD.siodPin;
    config.pin_sccb_scl = ACTIVE_BOARD.siocPin;
    config.pin_pwdn     = ACTIVE_BOARD.pwdnPin;
    config.pin_reset    = ACTIVE_BOARD.resetPin;
    config.frame_size   = getActiveFramesize();
    Serial.printf("[CAM] Target frame_size: %s (%d)\n",
                  framesizeLabel(config.frame_size), (int)config.frame_size);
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

static bool queueSnapshotFromBuf(const uint8_t* jpeg, size_t jpegLength,
                                 SnapshotSource source, TickType_t mutexWaitTicks) {
    if (!jpeg || jpegLength == 0 || jpegLength > MAX_JPEG_BYTES) return false;
    if (!sdReady || sdEjected || !sdMutex) return false;
    if (xSemaphoreTake(sdMutex, mutexWaitTicks) != pdTRUE) return false;

    bool queued = false;
    if (sdReady && !sdEjected && !sdSnapPending) {
        size_t needed = jpegLength + 2048;
        if (sdSnapCap < needed || !sdSnapBuf) {
            uint8_t* nb = sdSnapBuf
                ? (uint8_t*)heap_caps_realloc(sdSnapBuf, needed, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                : (uint8_t*)heap_caps_malloc(needed, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (nb) {
                sdSnapBuf = nb;
                sdSnapCap = needed;
            }
        }
        if (sdSnapBuf && sdSnapCap >= jpegLength) {
            memcpy(sdSnapBuf, jpeg, jpegLength);
            sdSnapLen = jpegLength;
            sdSnapSource = source;
            sdSnapPending = true;
            queued = true;
        }
    }
    xSemaphoreGive(sdMutex);
    return queued;
}

// ==========================================
// VISUAL ACTIVITY DETECTOR
// ==========================================

#if VISUAL_ACTIVITY_ENABLED

#if VISUAL_MAX_EVENTS_PER_DAY < 1
#error "VISUAL_MAX_EVENTS_PER_DAY must be at least 1"
#endif

#ifndef VISUAL_SAMPLE_STRIDE
#define VISUAL_SAMPLE_STRIDE 64        // Sample every Nth byte in JPEG scan payload
#endif

#ifndef VISUAL_MIN_BINS
#define VISUAL_MIN_BINS 64
#endif

static uint8_t* visualJpegBuf = nullptr;
static size_t visualJpegCap = 0;

static bool visualBaselineReady = false;
static uint32_t visualLastFrameCounter = 0;
static uint8_t visualConfirmCount = 0;

static size_t visualBaseLen = 0;
static uint16_t visualBaseMeanX100 = 0; // Mean * 100 (0..25500)

static bool visualHasTriggered = false;
static uint32_t visualLastTriggerMs = 0;

static size_t visualFindScanStart(const uint8_t* buf, size_t len) {
    if (!buf || len < 4) return 0;
    for (size_t i = 2; i + 1 < len; i++) {
        if (buf[i] == 0xFF && buf[i + 1] == 0xDA) { // SOS marker
            if (i + 4 > len) return 0;
            size_t sosLen = ((size_t)buf[i + 2] << 8) | buf[i + 3];
            size_t dataStart = i + 2 + sosLen;
            return (dataStart < len) ? dataStart : 0;
        }
    }
    return 0;
}

static uint16_t visualSampleMeanX100(const uint8_t* buf, size_t len) {
    size_t start = visualFindScanStart(buf, len);
    size_t end = (len >= 2 && buf[len - 2] == 0xFF && buf[len - 1] == 0xD9) ? (len - 2) : len;
    if (end <= start) {
        start = 0;
        end = len;
    }

    size_t span = end - start;
    if (span == 0) return 0;

    size_t stride = span / VISUAL_MIN_BINS;
    if (stride == 0) stride = 1;
    if ((size_t)VISUAL_SAMPLE_STRIDE < stride) stride = VISUAL_SAMPLE_STRIDE;

    uint32_t sum = 0;
    uint32_t count = 0;
    for (size_t i = start; i < end; i += stride) {
        sum += buf[i];
        count++;
    }
    if (count == 0) return 0;
    return (uint16_t)((sum * 100UL) / count);
}

static uint8_t visualCalcLightweightChangePercent(
    const uint8_t* buf,
    size_t len,
    size_t baseLen,
    uint16_t baseMeanX100
) {
    uint16_t curMeanX100 = visualSampleMeanX100(buf, len);

    // 1) Relative byte-size shift (0..100 scale)
    uint32_t sizePct = 0;
    if (baseLen > 0) {
        size_t diffLen = (len > baseLen) ? (len - baseLen) : (baseLen - len);
        sizePct = (diffLen * 100UL) / baseLen;
        if (sizePct > 100UL) sizePct = 100UL;
    }

    // 2) Sampled byte-mean shift (max raw byte delta is ~255 -> 25500 in x100)
    int32_t meanDiff = (int32_t)curMeanX100 - (int32_t)baseMeanX100;
    if (meanDiff < 0) meanDiff = -meanDiff;
    uint32_t meanPct = ((uint32_t)meanDiff * 100UL) / 2500UL; // ~25 byte avg shift = 100%
    if (meanPct > 100UL) meanPct = 100UL;

    // Combine conservatively (weighted blend)
    uint32_t combined = (sizePct * 60UL + meanPct * 40UL) / 100UL;
    return (combined > 100UL) ? 100U : (uint8_t)combined;
}

static uint8_t visualCountRecentEvents(int64_t nowEpoch) {
    return countRecentActivityEventsLocked(g_state.visual_event_epochs,
                                           g_state.visual_event_count,
                                           g_state.visual_event_head,
                                           VISUAL_MAX_EVENTS_PER_DAY,
                                           nowEpoch, "VISUAL");
}

static void visualRecordEvent() {
    recordActivityEvent(g_state.visual_event_epochs, g_state.visual_event_head,
                        g_state.visual_event_count,
                        VISUAL_MAX_EVENTS_PER_DAY, "VISUAL");
}

static bool visualQueueSnapshot(const uint8_t* jpeg, size_t jpegLength) {
    bool queued = queueSnapshotFromBuf(jpeg, jpegLength, SNAP_SOURCE_VISUAL, pdMS_TO_TICKS(100));
    if (queued) {
        Serial.printf("[VISUAL] Snapshot queued: %u bytes\n", (unsigned)jpegLength);
    }
    return queued;
}

void visualActivityTask(void* pvParameters) {
    (void)pvParameters;
    esp_task_wdt_add(NULL);
    Serial.println("[VISUAL] Lightweight activity detector started");

    visualJpegCap = VISUAL_MAX_JPEG_BYTES;
    visualJpegBuf = (uint8_t*)heap_caps_malloc(visualJpegCap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!visualJpegBuf) {
        Serial.println("[VISUAL] JPEG buffer allocation failed");
        esp_task_wdt_delete(NULL);
        vTaskDelete(NULL);
        return;
    }

#if VISUAL_SCAN_LOW_POWER
    uint32_t scanIntervalMs = VISUAL_SCAN_LOW_POWER_INTERVAL_MS;
#else
    uint32_t scanIntervalMs = VISUAL_SCAN_INTERVAL_MS;
#endif
    if (scanIntervalMs < 250) scanIntervalMs = 250;

    while (true) {
        esp_task_wdt_reset();

        if (!sdReady || sdEjected) {
            visualBaselineReady = false;
            visualConfirmCount = 0;
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(scanIntervalMs));

        if (!frameMutex || xSemaphoreTake(frameMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }

        size_t jpegLength = sharedJpegLen;
        uint32_t capturedFrameCounter = frameCounter;
        bool haveFrame = sharedJpegBuf && jpegLength > 0 && jpegLength <= visualJpegCap &&
                         capturedFrameCounter != visualLastFrameCounter;
        if (haveFrame) {
            memcpy(visualJpegBuf, sharedJpegBuf, jpegLength);
            visualLastFrameCounter = capturedFrameCounter;
        }
        xSemaphoreGive(frameMutex);

        if (!haveFrame) continue;

        uint16_t curMeanX100 = visualSampleMeanX100(visualJpegBuf, jpegLength);

        if (!visualBaselineReady) {
            visualBaseLen = jpegLength;
            visualBaseMeanX100 = curMeanX100;
            visualBaselineReady = true;
            visualConfirmCount = 0;
            Serial.printf("[VISUAL] Baseline established (len=%u)\n", (unsigned)jpegLength);
            continue;
        }

        uint32_t nowMs = millis();
        int64_t nowEpoch = getValidEpochNow();
        bool coolingDown = visualHasTriggered &&
                           ((uint32_t)(nowMs - visualLastTriggerMs) < VISUAL_CHANGE_COOLDOWN_MS);
        bool dailyLimitReached = visualCountRecentEvents(nowEpoch) >= VISUAL_MAX_EVENTS_PER_DAY;

        uint8_t changedPercent = visualCalcLightweightChangePercent(
            visualJpegBuf, jpegLength, visualBaseLen, visualBaseMeanX100);
        Serial.printf("[VISUAL] changedPercent=%u\n", changedPercent);

        if (coolingDown || dailyLimitReached || changedPercent < VISUAL_CHANGE_PERCENT_THRESHOLD) {
            visualConfirmCount = 0;
            // Gentle baseline drift toward current frame
            visualBaseLen = (visualBaseLen * 7 + jpegLength) / 8;
            visualBaseMeanX100 = (uint16_t)(((uint32_t)visualBaseMeanX100 * 7 + curMeanX100) / 8);
            continue;
        }

        if (visualConfirmCount < 255) visualConfirmCount++;
        Serial.printf("[VISUAL] Change %u%% confirmation %u/%u\n",
                      changedPercent, visualConfirmCount, VISUAL_CONFIRM_SCANS);
        if (visualConfirmCount < VISUAL_CONFIRM_SCANS) continue;

        if (visualQueueSnapshot(visualJpegBuf, jpegLength)) {
            visualLastTriggerMs = nowMs;
            visualHasTriggered = true;
            visualRecordEvent();
            Serial.printf("[VISUAL] EVENT accepted: %u%% change\n", changedPercent);
            visualBaseLen = jpegLength;
            visualBaseMeanX100 = curMeanX100;
            visualConfirmCount = 0;
        } else {
            Serial.println("[VISUAL] Snapshot not queued; will retry");
        }
    }
}
#endif // VISUAL_ACTIVITY_ENABLED


// ==========================================
// 17. FREERTOS TASKS
// ==========================================
void cameraCaptureTask(void* pvParameters) {
    (void)pvParameters;
    esp_task_wdt_add(NULL);
    uint32_t consecutiveCameraFailures = 0;

    while (true) {
        camera_fb_t* fb = esp_camera_fb_get();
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

        if (!isValidJpeg(fb->buf, fb->len)) {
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

        consecutiveCameraFailures = 0;
        esp_task_wdt_reset();

        bool updatedShared = false;
        if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
            if (fb->len > sharedJpegCap && fb->len <= MAX_JPEG_BYTES) {
                size_t nextCap = fb->len + 2048;
                if (nextCap > MAX_JPEG_BYTES) nextCap = MAX_JPEG_BYTES;
                uint8_t* nb = (uint8_t*)heap_caps_realloc(sharedJpegBuf, nextCap,
                                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (nb) { sharedJpegBuf = nb; sharedJpegCap = nextCap; }
            }
            if (sharedJpegBuf && fb->len <= sharedJpegCap) {
                memcpy(sharedJpegBuf, fb->buf, fb->len);
                sharedJpegLen = fb->len;
                frameCounter++;
                updatedShared = true;
            }

            if (updatedShared && sdReady && !sdEjected && !sdSnapPending &&
                (millis() - lastTimelapseQueueMs >= FALLBACK_INTERVAL_MS)) {
                if (queueSnapshotFromBuf(sharedJpegBuf, sharedJpegLen,
                                         SNAP_SOURCE_TIMELAPSE, pdMS_TO_TICKS(5))) {
                    lastTimelapseQueueMs = millis();
                }
            }
            xSemaphoreGive(frameMutex);
        }

        esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(35));
    }
}

void streamPushTask(void* pvParameters) {
    (void)pvParameters;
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
    const size_t CHUNK_SIZE = 4096;
    const uint32_t CLIENT_TIMEOUT_MS = 5000;

    uint8_t* localCopy = (uint8_t*)heap_caps_malloc(JPEG_BUFFER_CAPACITY,
                                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t localCap = localCopy ? JPEG_BUFFER_CAPACITY : 0;
    size_t localLen = 0;
    uint32_t currentFrameId = 0;

    if (!localCopy) Serial.println("[STREAM] PSRAM alloc failed");
    Serial.println("[STREAM] Chunked task started");

    while (true) {
        esp_task_wdt_reset();

        if (!g_wifiOnline || WiFi.status() != WL_CONNECTED || !s_netServicesStarted) {
            for (int i = 0; i < MAX_CLIENTS; i++) {
                if (activeClients[i]) {
                    activeClients[i].stop();
                    tx[i] = ClientTxState();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (streamServer.hasClient()) {
            WiFiClient newClient = streamServer.accept();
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
                    if (sharedJpegLen > localCap && sharedJpegLen <= MAX_JPEG_BYTES) {
                        size_t nextCap = sharedJpegLen + 2048;
                        if (nextCap > MAX_JPEG_BYTES) nextCap = MAX_JPEG_BYTES;
                        uint8_t* nb = (uint8_t*)heap_caps_realloc(
                            localCopy, nextCap,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                        if (nb) { localCopy = nb; localCap = nextCap; }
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
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void sdWriterTask(void* pvParameters) {
    (void)pvParameters;
    esp_task_wdt_add(NULL);

    while (true) {
        esp_task_wdt_reset();

        if (sdSnapPending) {
            if (xSemaphoreTake(sdMutex, pdMS_TO_TICKS(5000)) == pdTRUE) {
                bool snapshotSaved = false;
                SnapshotSource snapshotSource = sdSnapSource;
                if (sdSnapPending && sdSnapBuf && sdSnapLen > 0 && sdReady) {
                    snapshotSource = sdSnapSource;
                    snapshotSaved = writeSnapshotToSD(sdSnapBuf, sdSnapLen, snapshotSource);
                    if (!sdReady) {
                        unmountSdHardware();
                        g_sdTotalBytes = 0; g_sdUsedBytes = 0;
                    }
                }
                sdSnapPending = false;
                xSemaphoreGive(sdMutex);
                if (snapshotSaved && snapshotSource == SNAP_SOURCE_TIMELAPSE &&
                    !writeTimeState("timelapse")) {
                    Serial.println("[STATE] Failed to save state after timelapse");
                }
            }
        }

        unsigned long nowMs = millis();
        if (lastNvsEpochWriteMs == 0 ||
            (unsigned long)(nowMs - lastNvsEpochWriteMs) >= NVS_EPOCH_CHECKPOINT_MS) {
            saveEpochToNvs(false);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void sdMonitorTask(void* pvParameters) {
    (void)pvParameters;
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
                bool cardGone = (SD_FS.totalBytes() == 0) || !SD_FS.exists("/");
                if (cardGone) {
                    Serial.println("[SD] Card removed, pausing snapshots");
                    sdReady = false;
                    loggedNoCard = false;
                    g_sdTotalBytes = 0; g_sdUsedBytes = 0;
                    unmountSdHardware();
                }
                xSemaphoreGive(sdMutex);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2500));
    }
}

#if BOARD_HAS_MICROPHONE
bool initMic() {
    I2S.setPinsPdmRx(ACTIVE_BOARD.micClkPin, ACTIVE_BOARD.micDataPin);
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
    (void)pvParameters;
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

        bool netStreamingAllowed = (g_wifiOnline &&
                                    WiFi.status() == WL_CONNECTED && s_netServicesStarted);

        if (netStreamingAllowed && audioServer.hasClient()) {
            WiFiClient newClient = audioServer.accept();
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
                if (!netStreamingAllowed || !audioClients[i].connected()) {
                    audioClients[i].stop();
                } else {
                    activeCount++;
                }
            }
        }
        if (activeCount == 0 && s_prevActiveCount > 0 && netStreamingAllowed) {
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

        float rms = sampleCount > 0 ? sqrtf((float)sumSq / (float)sampleCount) : 0.0f;
        g_lastAudioRms = rms;

        unsigned long nowMs = millis();
        uint8_t recentAudioEvents = countRecentActivityEventsLocked(
            g_state.audio_event_epochs, g_state.audio_event_count,
            g_state.audio_event_head,
            AUDIO_MAX_EVENTS_PER_DAY, getValidEpochNow(), "AUDIO");

        if (rms >= NOISE_RMS_THRESHOLD &&
            (nowMs - s_lastNoiseTriggerMs >= NOISE_TRIGGER_COOLDOWN_MS) &&
            recentAudioEvents < NOISE_MAX_DAILY_TRIGGERS &&
            !sdEjected && sdReady && !sdSnapPending) {

            bool queued = false;
            if (frameMutex && xSemaphoreTake(frameMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                if (sharedJpegBuf && sharedJpegLen > 0 && sharedJpegLen <= MAX_JPEG_BYTES) {
                    queued = queueSnapshotFromBuf(sharedJpegBuf, sharedJpegLen,
                                                  SNAP_SOURCE_AUDIO, pdMS_TO_TICKS(20));
                }
                xSemaphoreGive(frameMutex);
            }

            if (queued) {
                s_lastNoiseTriggerMs = nowMs;
                recordActivityEvent(g_state.audio_event_epochs, g_state.audio_event_head,
                                    g_state.audio_event_count,
                                    AUDIO_MAX_EVENTS_PER_DAY, "AUDIO");
                g_noiseTriggerCount = g_noiseTriggerCount + 1;
                recentAudioEvents = countRecentActivityEventsLocked(
                    g_state.audio_event_epochs, g_state.audio_event_count,
                    g_state.audio_event_head,
                    AUDIO_MAX_EVENTS_PER_DAY, getValidEpochNow(), "AUDIO");
                Serial.printf("[AUDIO] Loud trigger rms=%.1f (daily %lu/%u)\n",
                              rms, (unsigned long)recentAudioEvents,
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
// 18. SETUP
// ==========================================
static bool connectWifiProfile(const char* ssid, const char* pass, const char* label) {
    if (!ssid || !ssid[0]) return false;
    Serial.printf("[WIFI] Trying %s \"%s\"...\n", label, ssid);
    WiFi.begin(ssid, pass);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
        esp_task_wdt_reset();
        delay(250);
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WIFI] %s connected\n", label);
        return true;
    }
    return false;
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Bipod ESP32 Camera ===");
    Serial.printf("[SYS] Profile: %s | LED=%d (active %s) | SD CS=%d\n",
                  ACTIVE_BOARD.name,
                  ACTIVE_BOARD.statusLedPin,
                  ACTIVE_BOARD.statusLedActiveHigh ? "high" : "low",
                  ACTIVE_BOARD.sdCsPin);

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

    frameMutex = xSemaphoreCreateMutex();
    sdMutex    = xSemaphoreCreateMutex();
    stateMutex = xSemaphoreCreateMutex();
    nvsMutex   = xSemaphoreCreateMutex();

    if (!frameMutex || !sdMutex || !stateMutex || !nvsMutex) {
        Serial.println("[FATAL] Mutex create failed");
        ESP.restart();
        return;
    }

    initNVS();
    bool haveNvsState = loadPersistedAppStateFromNvs();
    int64_t nvsEpoch = 0;
    bool haveNvsEpoch = loadEpochFromNvs(nvsEpoch);
    if (haveNvsEpoch && nvsEpoch > g_state.last_epoch) {
        g_state.last_epoch = nvsEpoch;
    }
    TimeState nvsState = g_state;

    sdReady = initSD();

    bool haveSdState = false;
    TimeState sdState = g_state;
    if (sdReady) {
        haveSdState = readTimeState();
        if (haveSdState) {
            sdState = g_state;
        } else {
            g_state = nvsState;
        }
    }

    if (haveNvsState && haveSdState && nvsState.last_epoch > sdState.last_epoch) {
        g_state = nvsState;
        Serial.println("[STATE] NVS state is newer than SD; using NVS snapshot");
    } else if (haveSdState) {
        g_state = sdState;
        if (haveNvsEpoch && nvsEpoch > g_state.last_epoch) {
            g_state.last_epoch = nvsEpoch;
        }
        Serial.println("[STATE] Restored runtime state from SD");
    } else if (haveNvsState || haveNvsEpoch) {
        g_state = nvsState;
        Serial.println("[STATE] Restored runtime state from NVS (SD unavailable or stale)");
    }

    bool hadState = haveNvsState || haveNvsEpoch || haveSdState;
    char prevSelfReason[24] = "";
    strncpy(prevSelfReason, g_state.last_boot_reason, sizeof(prevSelfReason) - 1);
    prevSelfReason[sizeof(prevSelfReason) - 1] = '\0';
    Serial.printf("[STATE] prev: last_epoch=%lld sync_epoch=%lld "
                  "total_boots=%lu prev_boot=%s\n",
                  (long long)g_state.last_epoch,
                  (long long)g_state.sync_epoch,
                  (unsigned long)g_state.total_boots,
                  g_state.last_boot_reason);

    if (hadState) {
        g_state.reboots_since_sync++;
        g_state.total_boots++;
        if (g_state.last_epoch > 0) {
            time_t estimate = g_state.last_epoch + REBOOT_OVERHEAD_S;
            struct timeval tv = { .tv_sec = estimate, .tv_usec = 0 };
            settimeofday(&tv, nullptr);
            Serial.printf("[STATE] seeded clock: ~%lld\n", (long long)estimate);
        }
    } else {
        g_state.total_boots = 1;
    }

    uint32_t ctr = 0;
    if (g_nvsReady && nvsMutex &&
        xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        ctr = g_nvs.getUInt(APP_NVS_KEY_BOOT_CTR, 0);
        ctr = (ctr + 1) % 100000;
        if (g_nvs.putUInt(APP_NVS_KEY_BOOT_CTR, ctr) == 0) {
            Serial.println("[NVS] Failed to update boot folder counter");
        }
        xSemaphoreGive(nvsMutex);
    } else {
        ctr = esp_random() % 100000;
    }
    bootFolderId = ctr;
    Serial.printf("[SYS] Boot folder id: %05lu\n", (unsigned long)bootFolderId);

    uint64_t jitterMs = (uint64_t)(esp_random() % 3600ULL) * 1000ULL;
    scheduledRebootMs = (uint64_t)millis() + REBOOT_INTERVAL_MS + jitterMs;

    Serial.printf("\n[MEM] PSRAM detected: %s\n", psramFound() ? "YES" : "NO");
    Serial.printf("[MEM] PSRAM free: %u KB\n", (unsigned)(ESP.getFreePsram() / 1024));

    if (!initCamera()) {
        Serial.println("[ERR] Camera init failed -> reboot in 10s");
        persistBeforeReboot("camera_init_failed");
        delay(10000);
        ESP.restart();
        return;
    }

    logBootReason();

    if (sdReady) {
        appendRebootLog(resetReasonString(esp_reset_reason()), prevSelfReason);
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(true);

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

    char ssid1[64] = {0}, pass1[128] = {0};
    char ssid2[64] = {0}, pass2[128] = {0};
    bool haveProfiles = loadStoredWiFiProfiles(ssid1, sizeof(ssid1), pass1, sizeof(pass1),
                                               ssid2, sizeof(ssid2), pass2, sizeof(pass2));

    if (!haveProfiles) {
        bool seededAlready = false;
        if (g_nvsReady && nvsMutex &&
            xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
            seededAlready = g_nvs.getBool(APP_NVS_KEY_FACTORY_SEEDED, false);
            xSemaphoreGive(nvsMutex);
        }
        if (!seededAlready && FACTORY_SSID1[0] != '\0') {
            Serial.println("[WIFI] First boot detected, seeding factory credentials into NVS");
            bool profilesSaved = saveStoredWiFiProfiles(FACTORY_SSID1, FACTORY_PASS1,
                                                        FACTORY_SSID2, FACTORY_PASS2);
            bool seedFlagSaved = false;
            if (profilesSaved && nvsMutex &&
                xSemaphoreTake(nvsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                seedFlagSaved = g_nvs.putBool(APP_NVS_KEY_FACTORY_SEEDED, true) > 0;
                xSemaphoreGive(nvsMutex);
            }
            if (!profilesSaved || !seedFlagSaved) {
                Serial.println("[NVS] Factory Wi-Fi profile seeding failed; will retry next boot");
            }
            haveProfiles = loadStoredWiFiProfiles(ssid1, sizeof(ssid1), pass1, sizeof(pass1),
                                                  ssid2, sizeof(ssid2), pass2, sizeof(pass2));
        }
        if (!haveProfiles) {
            Serial.println("[WIFI] No stored profiles available");
        }
    } else {
        Serial.printf("[WIFI] NVS profiles: primary=\"%s\" secondary=\"%s\"\n",
                      ssid1[0] ? ssid1 : "(none)", ssid2[0] ? ssid2 : "(none)");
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

    bool connected = connectWifiProfile(ssid1, pass1, "primary");
    if (!connected && ssid2[0]) {
        WiFi.disconnect(true);
        delay(100);
        connected = connectWifiProfile(ssid2, pass2, "secondary");
    }

    if (connected) {
        g_wifiOnline = true;
        String ipStr = WiFi.localIP().toString();
        Serial.printf("[WIFI] Connected! IP: %s | HTTP: http://%s/ | Stream: http://%s:%d/\n",
                      ipStr.c_str(), ipStr.c_str(), ipStr.c_str(), STREAM_PORT);
        triggerNtpSync(true);
    } else {
        g_wifiOnline = false;
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        Serial.println("[WIFI] All profiles failed. Offline mode: Wi-Fi radio off.");
    }

    saveEpochToNvs(true);
    savePersistedAppStateToNvs("power_on");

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
    httpServer.on("/resolution",  HTTP_GET,  handleHttpResolution);
    httpServer.on("/resolution",  HTTP_POST, handleHttpResolution);

    setNetworkServicesActive(g_wifiOnline && WiFi.status() == WL_CONNECTED);

    // Keep audio capture alive offline so noise-triggered snapshots still work.
#if BOARD_HAS_MICROPHONE
    if (initMic()) {
        if (xTaskCreatePinnedToCore(audioStreamTask, "AudioStream", 4096, NULL, 2, NULL, 0) != pdPASS) {
            Serial.println("[AUDIO] ERROR: Task creation failed");
        }
    }
#endif

    if (xTaskCreatePinnedToCore(cameraCaptureTask, "CamCapture", 8192, NULL, 2, NULL, 1) != pdPASS) {
        Serial.println("[FATAL] Camera task creation failed");
        ESP.restart();
        return;
    }

    if (xTaskCreatePinnedToCore(streamPushTask, "StreamPush", 8192, NULL, 1, NULL, 0) != pdPASS) {
        Serial.println("[ERR] Stream task creation failed");
    }

    if (xTaskCreatePinnedToCore(sdWriterTask, "SDWriter", 10240, NULL, 1, NULL, 0) != pdPASS) {
        Serial.println("[FATAL] SD writer task creation failed");
        ESP.restart();
        return;
    }

    if (xTaskCreatePinnedToCore(sdMonitorTask, "SDMonitor", 4096, NULL, 1, NULL, 0) != pdPASS) {
        Serial.println("[ERR] SD monitor task creation failed");
    }

#if VISUAL_ACTIVITY_ENABLED
    if (xTaskCreatePinnedToCore(visualActivityTask, "VisualActivity", 8192, NULL, 1, NULL, 1) != pdPASS) {
        Serial.println("[VISUAL] ERROR: Task creation failed");
    }
#else
    Serial.println("[VISUAL] Activity monitoring disabled");
#endif

    Serial.println("[SYS] Setup complete");
}

// ==========================================
// 19. LOOP
// ==========================================
void loop() {
    esp_task_wdt_reset();

    if (g_wifiOnline && WiFi.status() == WL_CONNECTED) {
        setNetworkServicesActive(true);
        httpServer.handleClient();
        markNtpSuccessFromBackground();
    } else {
        setNetworkServicesActive(false);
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

    if (WiFi.status() == WL_CONNECTED) {
        if (!g_wifiOnline) {
            g_wifiOnline = true;
            WiFi.setSleep(true);
            triggerNtpSync(true);
            Serial.printf("[WIFI] Reconnected: %s\n", WiFi.localIP().toString().c_str());
        } else if (ntpSynced && (millis() - lastNtpRefreshMs >= NTP_REFRESH_INTERVAL_MS)) {
            lastNtpRefreshMs = millis();
            triggerNtpSync(false);
        }
        wifiRetryActive = false;
    } else if (g_wifiOnline) {
        g_wifiOnline = false;
    }

    if (wifiRetryActive && millis() - wifiRetryStartMs >= 10000) {
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        wifiRetryActive = false;
        g_wifiOnline = false;
        Serial.println("[WIFI] Reconnect timeout. Wi-Fi radio off for low power.");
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

                Serial.printf("[WIFI] Starting bounded reconnect attempt to \"%s\"...\n",
                              useSsid);
            }
        }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
}
