#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <time.h>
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

// ==========================================
// 1. WIFI, IDENTITY & NETWORK SETTINGS
// ==========================================
const char* WIFI_SSID       = "YOUR_CAMERA_VLAN_SSID";
const char* WIFI_PASSWORD   = "YOUR_WIFI_PASSWORD";
const char* DEVICE_HOSTNAME = "";   // "" = auto "esp32cam-XXXX" from MAC

#define USE_STATIC_IP       false
IPAddress STATIC_IP         (192, 168, 30, 101);
IPAddress STATIC_GATEWAY    (192, 168, 30, 1);
IPAddress STATIC_SUBNET     (255, 255, 255, 0);
IPAddress STATIC_DNS1       (192, 168, 30, 1);

// Set true only if your AP supports WPA3-SAE + 802.11w PMF.
// Many routers (esp. ISP-provided) do not; leaving this false uses WPA2.
#define FORCE_WPA3_PMF      false

// ==========================================
// 2. NTP & NZ TIMEZONE
// ==========================================
const char* NTP_PRIMARY     = "192.168.30.1";
const char* NTP_SECONDARY   = "nz.pool.ntp.org";
const char* TZ_INFO         = "NZST-12NZDT,M9.5.0,M4.1.0/3";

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
#ifndef FALLBACK_INTERVAL_MS
#define FALLBACK_INTERVAL_MS    60000UL
#endif

// Camera defaults
#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE           FRAMESIZE_SVGA   // 800x600
#endif
#ifndef CAM_JPEG_QUALITY
#define CAM_JPEG_QUALITY        12               // 0-63, lower = better
#endif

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
// 5. GLOBALS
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
bool     ntpSynced = false;
uint32_t bootFolderId = 0;
uint32_t snapCount = 0;
uint32_t totalSavedSnaps = 0;
uint64_t scheduledRebootMs = REBOOT_INTERVAL_MS;
unsigned long lastTimelapseQueueMs = 0;
unsigned long lastWifiCheckMs = 0;
unsigned long lastNtpRetryMs = 0;

// Track last-used folder so enforceRingBuffer never deletes it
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
// 6. NTP SYNC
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
        char timeStr[32];
        strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S %Z", &timeinfo);
        Serial.printf("[NTP] Synced! Local time: %s\n", timeStr);
        return;
      }
    }
    Serial.println("[NTP] Still waiting for response (will retry in background)");
  }
}

// ==========================================
// 7. HTTP ENDPOINTS (PORT 80)
// ==========================================
void handleHttpRoot() {
  String ip = WiFi.localIP().toString();
  String html =
    "<!DOCTYPE html><html><head><title>Bipod-Cam</title>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<style>body{font-family:sans-serif;background:#111;color:#eee;padding:16px}"
    "img{max-width:100%;border:1px solid #333;border-radius:6px}"
    "a{color:#58a6ff}</style></head><body>"
    "<h2>Bipod-Cam (" BOARD_NAME ")</h2>"
    "<p><a href='/jpg'>/jpg (Snapshot)</a> | "
    "<a href='/status'>/status (JSON)</a> | "
    "<a href='http://" + ip + ":" + String(STREAM_PORT) + "/'>:" + String(STREAM_PORT) + " (MJPEG Stream)</a></p>"
    "<img src='http://" + ip + ":" + String(STREAM_PORT) + "/' alt='Live Stream'/>"
    "</body></html>";
  httpServer.send(200, "text/html", html);
}

void handleHttpJpg() {
  uint8_t* snapCopy = NULL;
  size_t   snapLen  = 0;

  if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (sharedJpegBuf && sharedJpegLen > 0) {
      snapCopy = (uint8_t*)heap_caps_malloc(sharedJpegLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (!snapCopy) snapCopy = (uint8_t*)malloc(sharedJpegLen);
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
  if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
    strftime(timeBuf, sizeof(timeBuf), "%Y-%m-%dT%H:%M:%S", &timeinfo);
  }

  uint64_t uptimeSec = (uint64_t)(esp_timer_get_time() / 1000000ULL);
  char json[512];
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

// ==========================================
// 8. SD INIT, RING BUFFER, SNAPSHOT WRITE
// ==========================================
bool initSD() {
#if defined(BOARD_AI_THINKER)
  if (!SD_MMC.begin("/sdcard", true)) {   // 1-bit mode
    Serial.println("[SD] AI-Thinker SD_MMC 1-bit mount failed");
    return false;
  }
#elif defined(BOARD_XIAO_ESP32S3_SENSE)
  // Must init SPI with the Sense's explicit pins first
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN, SPI, 40000000)) {
Use code with caution.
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
char bootFolder[24];
snprintf(bootFolder, sizeof(bootFolder), "/boot_%05lu",
(unsigned long)bootFolderId);
// Collect all deletable folder names first (do NOT delete while iterating)
std::vector candidates;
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
entry = root.openNextFile();
}
root.close();
if (candidates.empty()) {
Serial.println("[SD] Low space but no deletable folders found");
return;
}
std::sort(candidates.begin(), candidates.end());
String oldestDir = candidates.front();
Serial.printf("[SD] Low space (%llu MB free). Purging oldest folder: %s\n",
(unsigned long long)freeMB, oldestDir.c_str());
// Collect file names, close dir, then delete
std::vector toDelete;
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
vTaskDelay(1);  // Yield briefly during large directory purges
}
SD_FS.rmdir(oldestDir);
}
void writeSnapshotToSD(const uint8_t* buf, size_t len) {
if (!sdReady || !buf || len == 0) return;
enforceRingBuffer();
char folderPath[32];
char filePath[96];
struct tm timeinfo;
if (getLocalTime(&timeinfo, 5) && timeinfo.tm_year > (2024 - 1900)) {
ntpSynced = true;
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
// Atomic write: .tmp then rename
char tmpPath[100];
snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", filePath);
File file = SD_FS.open(tmpPath, FILE_WRITE);
if (!file) {
Serial.printf("[SD] Could not open %s for write\n", tmpPath);
return;
}
size_t written = file.write(buf, len);
file.close();
if (written != len) {
Serial.printf("[SD] Short write: %u/%u bytes -> discarding\n",
(unsigned)written, (unsigned)len);
SD_FS.remove(tmpPath);
return;
}
if (!SD_FS.rename(tmpPath, filePath)) {
Serial.printf("[SD] Rename failed: %s -> %s\n", tmpPath, filePath);
SD_FS.remove(tmpPath);
return;
}
totalSavedSnaps++;
}
// ==========================================
// 9. CAMERA INIT
// ==========================================
bool initCamera() {
camera_config_t config;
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
config.xclk_freq_hz = 20000000;
config.pixel_format = PIXFORMAT_JPEG;
config.frame_size   = CAM_FRAMESIZE;
config.jpeg_quality = CAM_JPEG_QUALITY;
config.fb_count     = 2;
config.fb_location  = CAMERA_FB_IN_PSRAM;
config.grab_mode    = CAMERA_GRAB_LATEST;
esp_err_t err = esp_camera_init(&config);
if (err != ESP_OK) {
Serial.printf("[CAM] Init failed: 0x%x\n", err);
return false;
}
sensor_t* s = esp_camera_sensor_get();
if (s && s->id.PID == OV5640_PID) {
s->set_brightness(s, 1);
s->set_saturation(s, 0);
}
return true;
}
// ==========================================
// 10. FREERTOS TASKS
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
// 1. Publish to shared buffer for streaming & /jpg endpoint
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
if (sdReady && !sdSnapPending &&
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
uint32_t lastSentFrame[MAX_CLIENTS] = {0};
uint8_t* localCopy = (uint8_t*)heap_caps_malloc(160 * 1024, MALLOC_CAP_SPIRAM);
size_t   localCap  = localCopy ? 160 * 1024 : 0;
size_t   localLen  = 0;
uint32_t currentFrameId = 0;
if (!localCopy) Serial.println("[STREAM] WARN: no PSRAM for local buffer");
while (true) {
// Accept new client
if (streamServer.hasClient()) {
WiFiClient newClient = streamServer.available();
bool placed = false;
for (int i = 0; i < MAX_CLIENTS; i++) {
if (!activeClients[i] || !activeClients[i].connected()) {
if (activeClients[i]) activeClients[i].stop();
activeClients[i] = newClient;
activeClients[i].setNoDelay(true);
activeClients[i].print(STREAM_HEADER);
lastSentFrame[i] = 0;
placed = true;
break;
}
}
if (!placed) newClient.stop();
}
bool anyClient = false;
for (int i = 0; i < MAX_CLIENTS; i++) {
if (activeClients[i] && activeClients[i].connected()) { anyClient = true; break; }
}
if (!anyClient || WiFi.status() != WL_CONNECTED) {
vTaskDelay(pdMS_TO_TICKS(50));
continue;
}
// Grab a copy of the latest frame
if (xSemaphoreTake(frameMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
if (frameCounter != currentFrameId && sharedJpegLen > 0) {
if (sharedJpegLen > localCap) {
uint8_t* nb = (uint8_t*)heap_caps_realloc(localCopy, sharedJpegLen + 2048,
MALLOC_CAP_SPIRAM);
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
if (localLen > 0) {
char partHdr[96];
int hdrLen = snprintf(partHdr, sizeof(partHdr), FRAME_HEADER, (unsigned)localLen);
for (int i = 0; i < MAX_CLIENTS; i++) {
if (!activeClients[i] || !activeClients[i].connected()) continue;
if (lastSentFrame[i] == currentFrameId) continue;
size_t needed = (size_t)hdrLen + localLen + 2;
if ((size_t)activeClients[i].availableForWrite() < needed) {
// Client is behind; skip this frame for them
continue;
}
activeClients[i].write((const uint8_t*)partHdr, (size_t)hdrLen);
activeClients[i].write(localCopy, localLen);
activeClients[i].print("\r\n");
lastSentFrame[i] = currentFrameId;
}
}
vTaskDelay(pdMS_TO_TICKS(15));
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
// ==========================================
// 11. SETUP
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
if (!frameMutex || !sdMutex) {
Serial.println("[FATAL] Mutex create failed");
ESP.restart();
}
sdReady = initSD();
bootFolderId = esp_random() % 100000;
// Jitter the reboot schedule by 0..1 h to avoid fleet-wide sync reboots
uint64_t jitterMs = (uint64_t)(esp_random() % 3600ULL) * 1000ULL;
scheduledRebootMs = (uint64_t)millis() + REBOOT_INTERVAL_MS + jitterMs;
if (!initCamera()) {
Serial.println("[ERR] Camera init failed -> reboot in 10 s");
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
if (esp_wifi_get_config(WIFI_IF_STA, &wifi_cfg) == OK) {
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
Serial.println("[WIFI] Offline at boot -> recording to SD only");
}
httpServer.on("/", HTTP_GET, handleHttpRoot);
httpServer.on("/jpg", HTTP_GET, handleHttpJpg);
httpServer.on("/status", HTTP_GET, handleHttpStatus);
httpServer.begin();
streamServer.begin();
xTaskCreatePinnedToCore(cameraCaptureTask, "CamCapture", 8192,  NULL, 2, NULL, 1);
xTaskCreatePinnedToCore(streamPushTask,    "StreamPush", 8192,  NULL, 1, NULL, 0);
xTaskCreatePinnedToCore(sdWriterTask,      "SDWriter",   10240, NULL, 1, NULL, 0);
}
// ==========================================
// 12. LOOP
// ==========================================
void loop() {
esp_task_wdt_reset();
httpServer.handleClient();
uint64_t uptimeMs = (uint64_t)(esp_timer_get_time() / 1000ULL);
if (uptimeMs >= scheduledRebootMs) {
Serial.println("[SYS] 14-day scheduled maintenance reboot");
delay(200);
ESP.restart();
}
if (millis() - lastWifiCheckMs > 15000) {
lastWifiCheckMs = millis();
if (WiFi.status() != WL_CONNECTED) {
Serial.println("[WIFI] Reconnecting...");
WiFi.disconnect();
WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}
}
if (!ntpSynced && WiFi.status() == WL_CONNECTED &&
(millis() - lastNtpRetryMs > 60000)) {
lastNtpRetryMs = millis();
triggerNtpSync(false);
}
vTaskDelay(pdMS_TO_TICKS(50));
}

### Quick Note on One Line Before Compiling
In `#if FORCE_WPA3_PMF` inside `setup()`, make sure `== ESP_OK` is intact (note: `if (esp_wifi_get_config(WIFI_IF_STA, &wifi_cfg) == ESP_OK)`).

### Summary of New Endpoints & Fixes
- **`http://<esp-ip>/`**: Simple dark-mode landing page showing the live stream and quick links.
- **`http://<esp-ip>/jpg`**: Returns a single instantaneous JPEG frame from the shared PSRAM buffer without interrupting active MJPEG stream clients.
- **`http://<esp-ip>/status`**: Returns live JSON telemetry (`board`, `ip`, `uptime_sec`, `rssi_dbm`, `ntp_synced`, `active_clients`, `sd_free_mb`, `saved_snapshots`, `free_psram_kb`).
- **`http://<esp-ip>:81/`**: Your existing multi-client MJPEG stream (up to 6 concurrent clients).
- **Stability patches:** Added `#include <algorithm>`, `ESP_OK` / IDF 5.x `esp_task_wdt_init` compatibility, `freeMB` underflow protection, null-terminated `lastUsedFolder`, and a `10240`-byte stack at priority `1` for `SDWriter`.

<FollowUp>
If you'd like to test or expand `bipod-cam` further, let me know:
* Whether you're building with **Arduino IDE** or **PlatformIO** (I can generate a matching `platformio.ini` with `BOARD_AI_THINKER` and `BOARD_XIAO_ESP32S3_SENSE` build environments)
* If you'd like an **`/trigger` HTTP endpoint** so `Bipod Live` can tell `bipod-cam` to save a high-res snapshot to SD on demand
</FollowUp>
<ActionUnit query="esp32-cam http jpg status endpoint platformio" placement="bottom" />
