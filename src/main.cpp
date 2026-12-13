#include <Arduino.h>
#include <WiFi.h>
#include <SD_MMC.h>
#include <esp_camera.h>
#include <Preferences.h>
#include <time.h>
#include <esp_timer.h>
#include <esp_sntp.h>
#include <esp_heap_caps.h>

#include "config.h"
#include "camera_pins.h"
#include "ring_buffer.h"
#include "motion_detect.h"
#include "avi_writer.h"
#include "clip_source.h"
#include "claude_client.h"
#include "mqtt_publisher.h"
#include "clip_queue.h"
#include "upload_client.h"
#include "wifi_extender.h"
#include "trailcam.h"
#include "wifi_setup.h"
#include "ota.h"

static JpegRingBuffer ring(PRE_FRAMES);
static MotionDetector motion(MOTION_THRESHOLD_PCT);
static MqttPublisher  mqtt;
static ClaudeClient   claude;

static char     device_id[5];  // 4 hex chars derived from the factory MAC
static char     hostname[32];  // DHCP name, setup access point "<hostname>-setup"
static uint32_t boot_count;    // persisted in NVS; disambiguates clips when NTP is unavailable

// CRC-16/CCITT of the factory MAC, so filenames from different devices don't
// collide when they land in the same upload directory.
static void initDeviceId() {
    uint64_t mac = ESP.getEfuseMac();
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < 6; ++i) {
        crc ^= (uint16_t)((mac >> (8 * i)) & 0xFF) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    snprintf(device_id, sizeof(device_id), "%04X", crc);
#ifdef HOSTNAME
    strlcpy(hostname, HOSTNAME, sizeof(hostname));
#else
    snprintf(hostname, sizeof(hostname), "esp32cam-%04x", crc);
#endif

    Preferences prefs;
    prefs.begin("esp32cam-ai", false);
    boot_count = prefs.getUInt("boots", 0) + 1;
    prefs.putUInt("boots", boot_count);
    prefs.end();
}

static bool timeValid() {
    return time(nullptr) > 1700000000;  // anything before Nov 2023 means SNTP hasn't synced
}

// Starts SNTP (it keeps re-syncing in the background) and waits briefly for a first sync.
static void initTime() {
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    uint32_t start = millis();
    while (WiFi.status() == WL_CONNECTED && !timeValid() && millis() - start < 5000) delay(100);
    delay(2000);  // let SNTP's DNS lookup finish; see stopTime()
    Serial.printf("time: %s\n", timeValid() ? "synced" : "not synced (using boot counter)");
}

// Call before the network goes away. An SNTP DNS lookup left pending over a Wi-Fi
// drop crashes the device: the next hostname connect clears the DNS cache, which
// runs SNTP's callback outside the lwIP lock (assert in udp_new_ip_type).
static void stopTime() {
    if (esp_sntp_enabled()) esp_sntp_stop();
}

// <dir>/<id>_YYYYMMDD_HHMMSS.avi (UTC), or <dir>/<id>_b<boot>_<millis>.avi before
// SNTP has synced. A numeric suffix is added if the name already exists.
// The card is mounted only at boot. Without one, clips are recorded into PSRAM
// and uploaded from there (see clipQueueHold).
static bool haveSd() { return SD_MMC.cardType() != CARD_NONE; }

#ifndef MEM_CLIP_MAX_KB
#define MEM_CLIP_MAX_KB 2560   // about the biggest clips seen; longer ones are cut short
#endif
// PSRAM left free while a clip is in memory: the AI summary needs about 650 KB.
static constexpr size_t MEM_CLIP_RESERVE = 900 * 1024;

// A buffer for recording a clip into PSRAM, as big as can be spared.
static uint8_t* allocClipBuffer(size_t& cap) {
    clipQueueDropHeld();  // an unsent clip gives way to the new one
    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    cap = largest > MEM_CLIP_RESERVE ? min(largest - MEM_CLIP_RESERVE, (size_t)MEM_CLIP_MAX_KB * 1024) : 0;
    if (cap < 256 * 1024) {
        Serial.printf("motion: only %u KB of PSRAM free, not recording\n", (unsigned)(largest >> 10));
        return nullptr;
    }
    return (uint8_t*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
}

static void makeClipPath(char* out, size_t n) {
    char stem[48];
    time_t now = time(nullptr);
    if (timeValid()) {
        struct tm tm;
        gmtime_r(&now, &tm);
        char ts[20];
        strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm);
        snprintf(stem, sizeof(stem), "%s/%s_%s", SD_RECORDINGS_DIR, device_id, ts);
    } else {
        snprintf(stem, sizeof(stem), "%s/%s_b%lu_%lu", SD_RECORDINGS_DIR, device_id,
                 (unsigned long)boot_count, (unsigned long)millis());
    }
    snprintf(out, n, "%s.avi", stem);
    for (int i = 1; haveSd() && SD_MMC.exists(out) && i < 100; ++i) {
        snprintf(out, n, "%s_%d.avi", stem, i);
    }
}

static bool initCamera() {
    camera_config_t c = {};
    c.ledc_channel = LEDC_CHANNEL_0;
    c.ledc_timer   = LEDC_TIMER_0;
    c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
    c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
    c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
    c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
    c.pin_xclk = XCLK_GPIO_NUM;
    c.pin_pclk = PCLK_GPIO_NUM;
    c.pin_vsync = VSYNC_GPIO_NUM;
    c.pin_href  = HREF_GPIO_NUM;
    c.pin_sccb_sda = SIOD_GPIO_NUM;
    c.pin_sccb_scl = SIOC_GPIO_NUM;
    c.pin_pwdn  = PWDN_GPIO_NUM;
    c.pin_reset = RESET_GPIO_NUM;
    c.xclk_freq_hz = 20000000;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size   = FRAMESIZE_VGA;
    c.jpeg_quality = 12;
    c.fb_count     = 2;
    c.fb_location  = CAMERA_FB_IN_PSRAM;
    c.grab_mode    = CAMERA_GRAB_LATEST;
    return esp_camera_init(&c) == ESP_OK;
}

static bool initWifi() {
    stopTime();
    bool ok = wifiConnect(extenderEnabled());  // AP+STA keeps the extender's AP up
    extenderBegin();  // follows the station's channel; restarts after the radio reset above
    if (ok) initTime();
    return ok;
}

#ifndef MOTION_COOLDOWN_S
#define MOTION_COOLDOWN_S 60
#endif
#ifndef IDLE_FPS
#define IDLE_FPS 2
#endif
#ifndef CLIP_FPS
#define CLIP_FPS 15
#endif
#ifndef WIFI_FAIL_LED_PIN
#define WIFI_FAIL_LED_PIN 4
#define WIFI_FAIL_LED_ON  HIGH
#endif

static void recordClip();

// Recording, AI calls, uploads and trail-camera runs take a long time. Drop the
// stale frames so the next comparison isn't against a scene from a minute ago
// (which would re-trigger) and the next clip's lead-in frames are actually from
// just before its trigger.
static void resetCapture() {
    motion.reset();
    ring.clear();
}

#ifdef TRAILCAM_WIFI_PASS
#ifndef TRAILCAM_HOURS
#define TRAILCAM_HOURS 0, 6, 12, 18
#endif

// True once per TRAILCAM_HOURS slot (UTC), and on the first call after boot.
// Without a synced clock, runs are spaced evenly from boot instead.
static bool trailcamDue() {
    static const int hours[] = {TRAILCAM_HOURS};
    static constexpr int N = sizeof(hours) / sizeof(hours[0]);
    static int64_t last_slot = -1;

    int64_t slot;
    if (timeValid()) {
        time_t now = time(nullptr);
        int64_t day  = now / 86400;
        int     hour = (now % 86400) / 3600;
        int latest = -1, last_of_day = 0;
        for (int h : hours) {
            if (h <= hour && h > latest) latest = h;
            if (h > last_of_day) last_of_day = h;
        }
        slot = latest >= 0 ? day * 24 + latest : (day - 1) * 24 + last_of_day;
    } else {
        slot = -2 - esp_timer_get_time() / (86400LL * 1000000 / N);  // negative: never equals a clock slot
    }
    if (slot == last_slot) return false;
    last_slot = slot;
    return true;
}
#else
static bool trailcamDue() { return false; }
#endif

// Collects from the trail cameras, uploading as it goes (plus anything a
// previous run couldn't upload).
static void collectTrailcams() {
    Serial.println("trailcam: collection starting");
    stopTime();
    mqtt.disconnect();
    sdPrune();
    trailcamCollect(initWifi);
    resetCapture();
    Serial.println("trailcam: collection finished");
}

static bool ensureWifi() {
    if (WiFi.status() == WL_CONNECTED) return true;
    Serial.println("wifi: disconnected, attempting reconnect");
    return initWifi();
}

// SD card fields for the status JSON. The card is mounted only at boot.
static String sdStatusJson() {
    uint8_t type = SD_MMC.cardType();
    if (type == CARD_NONE)
        return String("\"sd\":\"none\",\"clip_in_memory\":") + (clipQueueHolding() ? "true" : "false");
    int pending = 0;
    File dir = SD_MMC.open(SD_PENDING_DIR);
    if (dir) {
        for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
            if (!f.isDirectory()) pending++;
            f.close();
        }
        dir.close();
    }
    char b[160];
    snprintf(b, sizeof(b), "\"sd\":\"%s\",\"sd_total_mb\":%llu,\"sd_free_mb\":%llu,\"sd_pending\":%d",
             type == CARD_SDHC ? "sdhc" : type == CARD_SD ? "sd" : type == CARD_MMC ? "mmc" : "unknown",
             SD_MMC.totalBytes() >> 20, (SD_MMC.totalBytes() - SD_MMC.usedBytes()) >> 20, pending);
    return b;
}

// JSON for the web status page.
static String statusJson() {
    String ssid = WiFi.SSID();
    for (size_t i = 0; i < ssid.length(); i++)
        if (ssid[i] == '"' || ssid[i] == '\\' || (uint8_t)ssid[i] < 0x20) ssid.setCharAt(i, '?');
    char b[640];
    snprintf(b, sizeof(b),
             "{\"device\":\"%s\",\"hostname\":\"%s\",\"firmware\":\"%s %s\",\"build\":\"%s\",\"boot\":%lu,\"uptime_s\":%lu,"
             "\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi_dbm\":%d,\"channel\":%d,\"time_synced\":%s,"
             "\"free_heap\":%lu,\"min_free_heap\":%lu,\"free_psram\":%lu,\"ap_clients\":%d,\"ota\":%s}",
             device_id, hostname, __DATE__, __TIME__, otaBuildId(), (unsigned long)boot_count, (unsigned long)(millis() / 1000),
             WiFi.status() == WL_CONNECTED ? ssid.c_str() : "", WiFi.localIP().toString().c_str(),
             WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, (int)WiFi.channel(),
             timeValid() ? "true" : "false", (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
             (unsigned long)ESP.getFreePsram(), extenderClients(), otaEnabled() ? "true" : "false");
    String out(b);
    out.setCharAt(out.length() - 1, ',');  // replace the closing brace
    return out + sdStatusJson() + "}";
}

// An update needs internal RAM for the signature check: drop the TLS connection.
static void otaStarting() {
    mqtt.disconnect();
}

// Five flashes so a failed connection shows without a serial cable.
static void blinkWifiFailed() {
    pinMode(WIFI_FAIL_LED_PIN, OUTPUT);
    for (int i = 0; i < 5; ++i) {
        digitalWrite(WIFI_FAIL_LED_PIN, WIFI_FAIL_LED_ON);
        delay(150);
        digitalWrite(WIFI_FAIL_LED_PIN, !WIFI_FAIL_LED_ON);
        delay(350);
    }
}

// Asks the upload server for newer firmware (restarts into it if there is some).
static void checkForUpdate() {
    if (!otaPullDue()) return;
    ensureWifi();
    mqtt.disconnect();  // only one TLS connection fits in internal RAM
    otaPull();
    resetCapture();
}

static void sendQueuedClip() {
    if (!clipQueueDue()) return;
    ensureWifi();
    // Only one TLS connection fits in internal RAM.
    mqtt.disconnect();
    clipQueueSend();
    resetCapture();
}

void setup() {
    setCpuFrequencyMhz(160);  // the default 240 MHz runs warmer, for little gain here
    Serial.begin(115200);
    Serial.printf("\nesp32cam-ai boot, cpu %lu MHz\n", (unsigned long)getCpuFrequencyMhz());
    initDeviceId();
    Serial.printf("device id %s (%s), boot %lu, built %s %s\n", device_id, hostname, (unsigned long)boot_count,
                  __DATE__, __TIME__);
    wifiSetupBegin(hostname);

    if (!SD_MMC.begin("/sdcard", true)) {       // 1-bit mode, GPIO4 free
        Serial.println("SD init failed: clips will be kept in memory until uploaded");
    } else {
        if (!SD_MMC.exists(SD_RECORDINGS_DIR)) {
            SD_MMC.mkdir(SD_RECORDINGS_DIR);
        }
        SD_MMC.mkdir(SD_PENDING_DIR);
    }
    if (!initCamera()) {
        // Usually the sensor not answering on its bus: a restart often brings it
        // back, and a new build that can't start the camera is rolled back.
        Serial.println("camera init failed, restarting in 10 s");
        delay(10000);
        ESP.restart();
    }
    bool online = initWifi();
    // On a weak link one failed join is common, and the setup access point costs
    // 5 minutes of not recording: with networks saved, try twice more first.
    for (int i = 0; !online && wifiKnown() && i < 2; ++i) {
        Serial.println("wifi: retrying in 10 s");
        delay(10000);
        online = initWifi();
    }
    if (!online) {
        Serial.println("wifi connect failed");
        blinkWifiFailed();
        // Setup access point, to pick a network from a phone. With none saved it
        // waits for one; otherwise it closes after 5 minutes with nobody joined
        // (a router slow to come back after a power cut, say) and the camera
        // records offline, retrying Wi-Fi every few minutes.
        wifiRunPortal(5 * 60 * 1000UL);
        if (!initWifi()) Serial.println("wifi connect failed (continuing offline)");
    }
    webBegin(statusJson);
    otaBegin(hostname, otaStarting);
    mqtt.begin();

    Serial.println("boot: recording startup clip");
    recordClip();
}

void loop() {
    mqtt.loop();
    webPoll();
    otaPoll();

    // Retry a lost link periodically, not only when a clip needs uploading, so the
    // web pages and OTA come back. As an extender, the link matters more.
    static uint32_t last_wifi_check = 0;
    if (millis() - last_wifi_check >= (extenderEnabled() ? 30000UL : 300000UL)) {
        ensureWifi();
        last_wifi_check = millis();  // from the end: a failed reconnect takes longer than the interval
    }

    if (haveSd() && trailcamDue()) collectTrailcams();  // collection stores to the card
    sendQueuedClip();
    checkForUpdate();

    // Idle at a low rate: decoding every frame is what keeps the CPU busy.
    static uint32_t last_frame = 0;
    if (millis() - last_frame < 1000 / IDLE_FPS) { delay(10); return; }
    last_frame = millis();

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(10); return; }

    static uint32_t last_heartbeat = 0;
    static uint32_t frame_count = 0;
    static int      peak_changed = 0;

    frame_count++;
    int changed = motion.update(fb);
    if (changed > peak_changed) peak_changed = changed;

    uint32_t now = millis();
    if (now - last_heartbeat >= 10000) {
        Serial.printf("status: %lu frames, peak changed %d/%d cells, heap %lu, ap clients %d\n",
                      (unsigned long)frame_count, peak_changed, motion.thresholdCells(),
                      (unsigned long)ESP.getFreeHeap(), extenderClients());
        extenderPoll();
        peak_changed = 0;
        last_heartbeat = now;
    }

    ring.push(fb);
    esp_camera_fb_return(fb);

    static uint32_t last_clip_end = 0;
    if (motion.triggered(changed) && now - last_clip_end >= MOTION_COOLDOWN_S * 1000UL) {
        recordClip();
        sendQueuedClip();
        last_clip_end = millis();
    }
}

// Captures POST_FRAMES additional frames, writes the AVI containing the ring
// buffer + new frames, asks Claude for a summary, saves it, publishes via MQTT
// and queues both files for upload.
static void recordClip() {
    char avi_path[64];
    makeClipPath(avi_path, sizeof(avi_path));
    Serial.printf("motion: recording %s\n", avi_path);

    AviWriter w;
    uint8_t* mem = nullptr;  // the clip, when there's no SD card
    if (haveSd()) {
        if (!w.begin(avi_path, 640, 480)) return;
    } else {
        size_t cap;
        mem = allocClipBuffer(cap);
        if (!w.begin(mem, cap, 640, 480)) {
            if (mem) heap_caps_free(mem);
            Serial.println("motion: no memory for a clip");
            resetCapture();
            return;
        }
    }
    bool full = false;

    // Pre-trigger frames are IDLE_FPS apart and an AVI has one frame rate, so
    // each is repeated to make the lead-in play at the same speed as the rest.
    const size_t   pre         = ring.size();
    const uint32_t interval_ms = 1000 / CLIP_FPS;
    uint32_t repeat = 1;
    if (pre >= 2) {
        uint32_t gap = (ring.time(pre - 1) - ring.time(0)) / (pre - 1);
        repeat = max(1UL, (unsigned long)((gap + interval_ms / 2) / interval_ms));
    }

    uint32_t frames  = 0;
    uint32_t first_t = 0, last_t = 0;
    for (size_t i = 0; i < pre; ++i) {
        for (uint32_t r = 0; r < repeat && !full; ++r) full = !w.writeFrame(ring.data(i), ring.len(i)) && mem;
        if (!frames) first_t = ring.time(i);
        frames += repeat;
        last_t = ring.time(i);
    }
    int missed = 0, missed_in_row = 0;
    for (int i = 0; i < POST_FRAMES && !full; ++i) {
        if (frames) {
            while (millis() - last_t < interval_ms) delay(1);
        }
        camera_fb_t* f = esp_camera_fb_get();
        if (!f) {
            // Each miss is a driver timeout of seconds: give up rather than stall.
            ++missed;
            if (++missed_in_row >= 3) {
                Serial.println("motion: camera stopped giving frames, ending the clip");
                break;
            }
            continue;
        }
        missed_in_row = 0;
        uint32_t t = millis();
        full = !w.writeFrame(f->buf, f->len) && mem;
        esp_camera_fb_return(f);
        if (full) break;
        if (!frames++) first_t = t;
        last_t = t;
    }
    uint32_t us_per_frame = frames >= 2 ? (uint32_t)((uint64_t)(last_t - first_t) * 1000 / (frames - 1))
                                        : interval_ms * 1000;
    Serial.printf("motion: %lu frames, %.1f fps, %d missed\n", (unsigned long)frames,
                  us_per_frame ? 1e6f / us_per_frame : 0.0f, missed);
    if (full) Serial.printf("motion: clip full at %u KB, cut short\n", (unsigned)(w.size() >> 10));
    w.end(us_per_frame);

    char queued[72];
    const char* clip = avi_path;
    if (mem) {
        // Give back the room the clip didn't use, for the AI summary.
        if (void* p = heap_caps_realloc(mem, w.size(), MALLOC_CAP_SPIRAM)) mem = (uint8_t*)p;
        Serial.printf("motion: clip is %u KB, in memory\n", (unsigned)(w.size() >> 10));
    } else {
        // Queue it straight away, so a power cut from here on can't lose the upload.
        snprintf(queued, sizeof(queued), "%s%s", SD_PENDING_DIR, strrchr(avi_path, '/'));
        clip = queued;
        if (!SD_MMC.rename(avi_path, queued)) {
            Serial.printf("motion: cannot queue %s\n", avi_path);
            clip = avi_path;
        }
    }

    ensureWifi();

    // Only one TLS connection fits in internal RAM, so MQTT holds one just to publish.
    mqtt.disconnect();

    String summary, plates;
    bool summarised;
    if (mem) {
        MemClipSource src(mem, w.size());
        summarised = claude.summarise(src, CLAUDE_SAMPLE_FRAMES, summary, plates);
    } else {
        FileClipSource src(SD_MMC.open(clip, FILE_READ));
        summarised = src.ok() && claude.summarise(src, CLAUDE_SAMPLE_FRAMES, summary, plates);
    }
    if (!summarised) {
        summary = "{\"description\":\"(ai summary unavailable)\",\"has_vehicle\":false,\"plates\":[]}"; // file injected below
    }

    if (mem) {
        clipQueueHold(mem, w.size(), strrchr(avi_path, '/') + 1, summary);  // the queue frees it
    } else {
        char txt_path[80];
        snprintf(txt_path, sizeof(txt_path), "%s.txt", clip);
        File t = SD_MMC.open(txt_path, FILE_WRITE);
        if (t) { t.print(summary); t.close(); }
    }

    // Inject file path into the JSON object before publishing.
    String payload = String("{\"file\":\"") + avi_path + "\"," + summary.substring(1);

    Serial.printf("summary: %s\n", payload.c_str());
    if (plates.length()) Serial.printf("plates: %s\n", plates.c_str());

    Serial.printf("motion: publishing to %s\n", MQTT_TOPIC);
    bool ok = mqtt.publish(MQTT_TOPIC, payload.c_str());
    Serial.printf("motion: publish %s\n", ok ? "ok" : "failed");

    if (plates.length()) {
        Serial.printf("motion: publishing plates to %s\n", MQTT_PLATES_TOPIC);
        mqtt.publish(MQTT_PLATES_TOPIC, plates.c_str());
    }

    clipQueueNotify();
    sdPrune();
    resetCapture();
}
