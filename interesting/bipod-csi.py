/*
 * BIPOD-CSI-NODE (ESP32-S3)
 * Single-firmware 2.4 GHz Wi-Fi CSI Motion Detector
 *
 * Default: Passive RX Sniffer (zero RF emissions)
 * Uncomment NODE_ROLE_TX below to turn a board into a dedicated TX beacon.
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_now.h"
#include <math.h>

// ==========================================
// 1. BUILD ROLE TOGGLE
// ==========================================
//#define NODE_ROLE_TX        // Uncomment ONLY for the 1 transmitter board

#define WIFI_CHANNEL        6     // Lock all boards to channel 1, 6, or 11
#define TX_INTERVAL_MS      15    // ~66 Hz beacon rate in TX mode
#define MOTION_THRESHOLD    1.8f  // Adjust based on Serial Plotter baseline
#define WINDOW_SIZE         25    // Rolling packet window (~0.4s at 66 Hz)
#define SUBCARRIER_COUNT    52    // Active L-LTF subcarriers in 20 MHz HT20

// Optional onboard LED pin (-1 to disable, 21 for XIAO ESP32-S3, 48/2 for DevKit)
#define STATUS_LED_PIN      -1

// ==========================================
// 2. SHARED BEACON PACKET & STATE
// ==========================================
struct __attribute__((packed)) CsiBeaconPacket {
    char magic[8];      // "BIPODCSI"
    uint32_t seq;
};

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

#ifndef NODE_ROLE_TX
// Ring buffer of normalized subcarrier amplitudes
static float s_ampHistory[WINDOW_SIZE][SUBCARRIER_COUNT];
static uint8_t s_histIdx = 0;
static uint8_t s_histCount = 0;
static volatile uint32_t s_csiPackets = 0;
static volatile bool s_lockedToTxNode = false;
static portMUX_TYPE s_csiMux = portMUX_INITIALIZER_UNLOCKED;

// Compute mean temporal standard deviation across all 52 subcarriers
static float computeMotionScore() {
    if (s_histCount < 10) return 0.0f;

    float totalStd = 0.0f;
    for (int sc = 0; sc < SUBCARRIER_COUNT; sc++) {
        float sum = 0.0f;
        for (int w = 0; w < s_histCount; w++) {
            sum += s_ampHistory[w][sc];
        }
        float mean = sum / s_histCount;

        float varSum = 0.0f;
        for (int w = 0; w < s_histCount; w++) {
            float d = s_ampHistory[w][sc] - mean;
            varSum += d * d;
        }
        totalStd += sqrtf(varSum / s_histCount);
    }
    return totalStd / SUBCARRIER_COUNT;
}

// Wi-Fi CSI Hardware Interrupt Callback
static void IRAM_ATTR onCsiRx(void* ctx, wifi_csi_info_t* info) {
    if (!info || !info->buf || info->len < 128) return;

    // Check if packet came from our dedicated TX beacon
    bool isOurBeacon = false;
    if (info->payload && info->payload_len >= 8) {
        // Look for "BIPODCSI" magic bytes in ESP-NOW payload
        for (int i = 0; i <= (int)info->payload_len - 8; i++) {
            if (memcmp(&info->payload[i], "BIPODCSI", 8) == 0) {
                isOurBeacon = true;
                break;
            }
        }
    }

    // Once we hear a dedicated TX node, ignore background router traffic
    if (isOurBeacon) {
        s_lockedToTxNode = true;
    } else if (s_lockedToTxNode) {
        return;
    }

    // Extract 52 active subcarriers (skip DC null & guard bands)
    // ESP32 CSI buffer stores interleaved [Imaginary, Real] int8 pairs
    const int8_t* raw = info->buf;
    float amps[SUBCARRIER_COUNT];
    float meanAmp = 0.0f;
    int idx = 0;

    for (int k = -26; k <= 26; k++) {
        if (k == 0) continue; // Skip DC subcarrier
        int bufPos = (k < 0) ? (64 + k) * 2 : k * 2;
        float im = (float)raw[bufPos];
        float re = (float)raw[bufPos + 1];
        float mag = sqrtf(re * re + im * im);
        amps[idx++] = mag;
        meanAmp += mag;
    }

    meanAmp /= SUBCARRIER_COUNT;
    if (meanAmp < 1.0f) return;

    // Normalize by packet mean to cancel AGC gain jumps
    portENTER_CRITICAL_ISR(&s_csiMux);
    for (int i = 0; i < SUBCARRIER_COUNT; i++) {
        s_ampHistory[s_histIdx][i] = amps[i] / meanAmp;
    }
    s_histIdx = (s_histIdx + 1) % WINDOW_SIZE;
    if (s_histCount < WINDOW_SIZE) s_histCount++;
    s_csiPackets++;
    portEXIT_CRITICAL_ISR(&s_csiMux);
}
#endif

// ==========================================
// 3. SETUP & LOOP
// ==========================================
void setup() {
    Serial.begin(115200);
    delay(500);

    if (STATUS_LED_PIN >= 0) {
        pinMode(STATUS_LED_PIN, OUTPUT);
        digitalWrite(STATUS_LED_PIN, LOW);
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

#ifdef NODE_ROLE_TX
    Serial.println("=== BIPOD-CSI: TX BEACON MODE ===");
    esp_wifi_set_promiscuous(false);
    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERR] ESP-NOW init failed");
        while (true) delay(1000);
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = WIFI_CHANNEL;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
#else
    Serial.println("=== BIPOD-CSI: PASSIVE RX MODE ===");
    wifi_csi_config_t csiCfg = {};
    csiCfg.lltf_en           = true;
    csiCfg.htltf_en          = false;
    csiCfg.stbc_htltf2_en    = false;
    csiCfg.ltf_merge_en      = true;
    csiCfg.channel_filter_en = false;
    csiCfg.manu_scale        = false;

    esp_wifi_set_csi_config(&csiCfg);
    esp_wifi_set_csi_rx_cb(&onCsiRx, nullptr);
    esp_wifi_set_csi(true);
#endif
}

void loop() {
#ifdef NODE_ROLE_TX
    static uint32_t seq = 0;
    CsiBeaconPacket pkt = { {'B','I','P','O','D','C','S','I'}, seq++ };
    esp_now_send(BROADCAST_MAC, (uint8_t*)&pkt, sizeof(pkt));
    delay(TX_INTERVAL_MS);
#else
    static unsigned long lastPrintMs = 0;
    unsigned long now = millis();

    if (now - lastPrintMs >= 100) { // 10 Hz telemetry output
        lastPrintMs = now;

        portENTER_CRITICAL(&s_csiMux);
        float score = computeMotionScore();
        uint32_t pkts = s_csiPackets;
        portEXIT_CRITICAL(&s_csiMux);

        bool triggered = (score > MOTION_THRESHOLD);
        if (STATUS_LED_PIN >= 0) {
            digitalWrite(STATUS_LED_PIN, triggered ? HIGH : LOW);
        }

        // Formatted for Arduino Serial Plotter
        Serial.printf("Motion:%.3f,Threshold:%.2f,Trigger:%d,Pkts:%lu\n",
                      score, MOTION_THRESHOLD, triggered ? 3 : 0, (unsigned long)pkts);
    }
#endif
}
