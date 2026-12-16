#include <Arduino.h>
#include <WiFi.h>
#include <SD_MMC.h>
#include <esp_camera.h>
#include <Preferences.h>
#include <time.h>
#include <esp_timer.h>
#include <esp_sntp.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_sleep.h>

#include "config.h"
#include "camera_pins.h"
#include "ring_buffer.h"
#include "motion_detect.h"
#include "avi_writer.h"
#include "clip_source.h"
#include "clip_queue.h"
#include "upload_client.h"
#include "wifi_extender.h"
#include "trailcam.h"
#include "wifi_setup.h"
#include "ota.h"
#include "camera_name.h"

static JpegRingBuffer ring(PRE_FRAMES);
static MotionDetector motion(MOTION_THRESHOLD_PCT);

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
#define MEM_CLIP_MAX_KB BOARD_MEM_CLIP_MAX_KB   // longer clips are cut short
#endif
// PSRAM left free while recording a clip into memory, for everything else.
static constexpr size_t MEM_CLIP_RESERVE = 256 * 1024;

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

static void makeClipPath(char* out, size_t n, const char* suffix = "") {
    char stem[48];
    time_t now = time(nullptr);
    if (timeValid()) {
        struct tm tm;
        gmtime_r(&now, &tm);
        char ts[20];
        strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tm);
        snprintf(stem, sizeof(stem), "%s/%s_%s%s", SD_RECORDINGS_DIR, device_id, ts, suffix);
    } else {
        snprintf(stem, sizeof(stem), "%s/%s_b%lu_%lu%s", SD_RECORDINGS_DIR, device_id,
                 (unsigned long)boot_count, (unsigned long)millis(), suffix);
    }
    snprintf(out, n, "%s.avi", stem);
    for (int i = 1; haveSd() && SD_MMC.exists(out) && i < 100; ++i) {
        snprintf(out, n, "%s_%d.avi", stem, i);
    }
}

// Frees the camera's control bus (SCCB, I2C-like). If a restart catches the
// sensor mid-transfer, it holds SDA low waiting for clocks that never come, and
// every register write fails ("I2C bus is still busy", "Failed to set frame
// size") until someone clocks it out; powering it down via PWDN doesn't. So:
// clock SCL until SDA is released, then send a STOP.
static void sccbBusRecover() {
    const int sda = SIOD_GPIO_NUM, scl = SIOC_GPIO_NUM;
    pinMode(sda, INPUT_PULLUP);
    pinMode(scl, OUTPUT_OPEN_DRAIN);
    digitalWrite(scl, HIGH);
    delayMicroseconds(10);
    const bool stuck = digitalRead(sda) == LOW;
    int pulses = 0;
    while (digitalRead(sda) == LOW && pulses < 16) {
        digitalWrite(scl, LOW);
        delayMicroseconds(10);
        digitalWrite(scl, HIGH);
        delayMicroseconds(10);
        ++pulses;
    }
    pinMode(sda, OUTPUT_OPEN_DRAIN);  // STOP: SDA rises while SCL is high
    digitalWrite(sda, LOW);
    delayMicroseconds(10);
    digitalWrite(sda, HIGH);
    delayMicroseconds(10);
    pinMode(sda, INPUT);
    pinMode(scl, INPUT);
    if (stuck) Serial.printf("camera: control bus was stuck; %d clock pulse(s) %s\n", pulses,
                             pulses < 16 ? "freed it" : "didn't free it");
}

// Motion detection runs on small frames; a clip switches the sensor up to
// CLIP_FRAMESIZE while it records.
static constexpr framesize_t IDLE_FRAMESIZE = FRAMESIZE_VGA;
#ifndef CLIP_FRAMESIZE
#define CLIP_FRAMESIZE BOARD_CLIP_FRAMESIZE
#endif

static bool idle_size_set = false;  // the sensor is known to be at IDLE_FRAMESIZE

// Whether a JPEG is w x h, from its frame header. The driver can't say: it labels
// every frame with the size last set, including ones captured before that.
static bool jpegIs(const uint8_t* p, size_t len, uint16_t w, uint16_t h) {
    for (size_t i = 2; i + 9 < len && p[i] == 0xFF;) {
        const uint8_t marker = p[i + 1];
        if (marker >= 0xC0 && marker <= 0xC2)
            return ((p[i + 5] << 8) | p[i + 6]) == h && ((p[i + 7] << 8) | p[i + 8]) == w;
        i += 2 + ((p[i + 2] << 8) | p[i + 3]);
    }
    return false;
}

// Switches the sensor and throws away frames until one arrives at the new size.
static bool setFrameSize(framesize_t size) {
    sensor_t* s = esp_camera_sensor_get();
    if (!s) return false;
    const uint32_t t0 = millis();
    idle_size_set = false;
    const bool accepted = s->set_framesize(s, size) == 0;
    bool ok = false;
    while (accepted && !ok && millis() - t0 < 2000) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) break;  // a driver timeout of seconds: don't wait for another
        ok = jpegIs(fb->buf, fb->len, resolution[size].width, resolution[size].height);
        esp_camera_fb_return(fb);
    }
    Serial.printf("camera: %s %ux%u after %lu ms\n", ok ? "at" : "failed to switch to",
                  resolution[size].width, resolution[size].height, (unsigned long)(millis() - t0));
    if (size == IDLE_FRAMESIZE) idle_size_set = ok;
    return ok;
}

static bool initCamera() {
    sccbBusRecover();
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
    // The driver sizes its frame buffers here, once, so start at the clip size:
    // started at VGA, bigger frames would be cut off.
    c.frame_size   = CLIP_FRAMESIZE;
    c.jpeg_quality = 12;
    c.fb_count     = 2;
    c.fb_location  = CAMERA_FB_IN_PSRAM;
    c.grab_mode    = CAMERA_GRAB_LATEST;
    if (esp_camera_init(&c) != ESP_OK) return false;
    setFrameSize(IDLE_FRAMESIZE);  // if this fails, loop() tries again
    return true;
}

// PWDN high powers the OV2640 down. Also run at every software restart, so the
// sensor starts the next boot from reset as it does after a power cut, rather
// than powered and mid-frame (after which it can give no frames at all).
static void cameraPowerDown() {
    if (PWDN_GPIO_NUM < 0) return;
    pinMode(PWDN_GPIO_NUM, OUTPUT);
    digitalWrite(PWDN_GPIO_NUM, HIGH);
}

static void resetCapture();

// Stops the camera and holds the sensor powered down long enough to really
// reset it, as a power cut would. Its own 10 ms power cycle on init isn't
// always enough after a software restart.
static void cameraOff() {
    esp_camera_deinit();  // harmless if it isn't running
    cameraPowerDown();
    delay(1000);
}

// The fullest restart firmware can do, nearest to pressing the reset button:
// the camera powered down first, then a short deep sleep, whose wake-up resets
// more of the chip than ESP.restart(). After the camera failed to start, plain
// software restarts once looped all night without bringing it back.
// Unmounts the SD card, so it's idle with its files closed. Deep sleep keeps
// the card powered, and a card left mid-command can ignore the next boot's
// init until the power is cut (seen on C375: sdmmc_card_init 0x107).
static void sdOff() {
    if (SD_MMC.cardType() == CARD_NONE) return;
    SD_MMC.end();
    Serial.println("sd: unmounted");
}

[[noreturn]] static void hardRestart(const char* why) {
    Serial.printf("restart: %s\n", why);
    sdOff();
    cameraOff();
    esp_sleep_enable_timer_wakeup(500 * 1000);
    esp_deep_sleep_start();
}

#ifndef CAMERA_STALL_S
#define CAMERA_STALL_S 30    // no frames this long: restart the camera
#endif
#ifndef CAMERA_RETRY_S
#define CAMERA_RETRY_S 60    // then again this often
#endif
#ifndef CAMERA_REBOOT_S
#define CAMERA_REBOOT_S 90   // and the board after this long (restarting the camera alone rarely helps)
#endif
#ifndef CAMERA_REBOOT_AGAIN_S
#define CAMERA_REBOOT_AGAIN_S 1800  // or this long, after CAMERA_REBOOT_TRIES that didn't help
#endif
#ifndef CAMERA_REBOOT_TRIES
#define CAMERA_REBOOT_TRIES 3
#endif

// Restarts the watchdog has made in a row for the camera. In RTC memory, which
// survives restarts; the magic number tells it from power-on garbage.
RTC_NOINIT_ATTR static uint32_t cam_reboots_magic;
RTC_NOINIT_ATTR static uint32_t cam_reboots;
static constexpr uint32_t kCamRebootsMagic = 0x43414d52;  // "CAMR"

static uint32_t last_good_frame = 0;  // millis() of the camera's last frame

// Called with whether the camera just gave a frame (or failed to start: it
// gives none then). Without frames, restarts the camera after CAMERA_STALL_S and
// every CAMERA_RETRY_S after, and the board (hardRestart()) after
// CAMERA_REBOOT_S: on 2372, a camera stuck after a software restart failed every
// re-init but usually started after the deep-sleep restart. After
// CAMERA_REBOOT_TRIES such restarts in a row the camera may be dead, so the next
// wait CAMERA_REBOOT_AGAIN_S; the board stays online meanwhile either way. Not the board while a new build is
// on trial: that would roll it back, and the stall is more likely left over from
// the restart into it than the new build's fault; it's marked good after a minute.
static void cameraWatchdog(bool got_frame) {
    static uint32_t last_try = 0;
    static int tries = 0;
    const uint32_t now = millis();
    if (cam_reboots_magic != kCamRebootsMagic) {
        cam_reboots_magic = kCamRebootsMagic;
        cam_reboots = 0;
    }
    if (got_frame) {
        if (tries || cam_reboots) Serial.println("camera: frames again");
        last_good_frame = now;
        tries = 0;
        cam_reboots = 0;
        return;
    }
    const uint32_t since = now - last_good_frame;
    const uint32_t reboot_s = cam_reboots < CAMERA_REBOOT_TRIES ? CAMERA_REBOOT_S : CAMERA_REBOOT_AGAIN_S;
    if (since >= reboot_s * 1000UL && !otaOnTrial()) {
        ++cam_reboots;
        hardRestart("camera gave no frames");
    }
    if (since < CAMERA_STALL_S * 1000UL) return;
    if (tries && now - last_try < CAMERA_RETRY_S * 1000UL) return;
    ++tries;
    last_try = now;
    Serial.printf("camera: no frames for %lu s, restarting it\n", (unsigned long)(since / 1000));
    cameraOff();
    if (!initCamera()) Serial.println("camera: restart failed");
    resetCapture();
}

// Mounts the SD card in 1-bit mode (GPIO4, the flash LED, stays free). A card
// that doesn't answer gets two more tries, the last at the slower default
// clock, before the camera falls back to keeping clips in memory.
static bool initSd() {
#ifdef SD_CLK_GPIO_NUM
    pinMode(SD_CS_GPIO_NUM, OUTPUT);
    digitalWrite(SD_CS_GPIO_NUM, HIGH);
    SD_MMC.setPins(SD_CLK_GPIO_NUM, SD_CMD_GPIO_NUM, SD_D0_GPIO_NUM);
#endif
    static const int kFreqKhz[] = {BOARD_MAX_SDMMC_FREQ, BOARD_MAX_SDMMC_FREQ, SDMMC_FREQ_DEFAULT};
    for (int i = 0; i < 3; ++i) {
        if (i) {
            SD_MMC.end();
            delay(500);
            Serial.printf("sd: no answer, trying again (%d kHz)\n", kFreqKhz[i]);
        }
        if (SD_MMC.begin("/sdcard", true, false, kFreqKhz[i])) {
            if (i) Serial.println("sd: mounted on retry");
            return true;
        }
    }
    return false;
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
#define CLIP_FPS 5
#endif
#ifndef WIFI_FAIL_LED_PIN
#define WIFI_FAIL_LED_PIN BOARD_WIFI_FAIL_LED_PIN
#define WIFI_FAIL_LED_ON  BOARD_WIFI_FAIL_LED_ON
#endif

// lead_in: start with the ring buffer's frames from before the trigger.
static void recordClip(bool lead_in = true, int post_frames = POST_FRAMES, const char* suffix = "");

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
static const char* resetReason() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:   return "power on";
        case ESP_RST_EXT:       return "reset pin";
        case ESP_RST_SW:        return "software";
        case ESP_RST_PANIC:     return "crash";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:       return "watchdog";
        case ESP_RST_DEEPSLEEP: return "restart (deep sleep)";
        case ESP_RST_BROWNOUT:  return "brownout";
        default:                return "other";
    }
}

static String statusJson() {
    String ssid = WiFi.SSID();
    for (size_t i = 0; i < ssid.length(); i++)
        if (ssid[i] == '"' || ssid[i] == '\\' || (uint8_t)ssid[i] < 0x20) ssid.setCharAt(i, '?');
    char b[640];
    snprintf(b, sizeof(b),
             "{\"device\":\"%s\",\"hostname\":\"%s\",\"firmware\":\"%s %s\",\"build\":\"%s\",\"boot\":%lu,\"uptime_s\":%lu,"
             "\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi_dbm\":%d,\"channel\":%d,\"time_synced\":%s,"
             "\"free_heap\":%lu,\"min_free_heap\":%lu,\"free_psram\":%lu,\"psram_total\":%lu,\"ap_clients\":%d,\"ota\":%s,"
             "\"reset_reason\":\"%s\",\"frame_age_s\":%lu}",
             device_id, hostname, __DATE__, __TIME__, otaBuildId(), (unsigned long)boot_count, (unsigned long)(millis() / 1000),
             WiFi.status() == WL_CONNECTED ? ssid.c_str() : "", WiFi.localIP().toString().c_str(),
             WiFi.status() == WL_CONNECTED ? (int)WiFi.RSSI() : 0, (int)WiFi.channel(),
             timeValid() ? "true" : "false", (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
             (unsigned long)ESP.getFreePsram(), (unsigned long)ESP.getPsramSize(), extenderClients(), otaEnabled() ? "true" : "false",
             resetReason(), (unsigned long)((millis() - last_good_frame) / 1000));
    String out(b);
    out.setCharAt(out.length() - 1, ',');  // replace the closing brace
    return out + "\"name\":\"" + cameraName() + "\"," + sdStatusJson() + "}";  // name: no '"' or '\\' allowed
}

// Five flashes so a failed connection shows without a serial cable.
static void blinkWifiFailed() {
    if (WIFI_FAIL_LED_PIN < 0) return;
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
    otaPull();
    resetCapture();
}

static void sendQueuedClip() {
    if (!clipQueueDue()) return;
    ensureWifi();
    clipQueueSend();
    resetCapture();
}

#ifndef SNAP_SECONDS
#define SNAP_SECONDS 5
#endif
#ifndef SNAP_SETTLE_MS
#define SNAP_SETTLE_MS 1200  // for the exposure to settle at the clip size
#endif

static bool recording = false;  // in recordClip(), which sets the frame size itself
static bool snap_due = false;  // /snap asked for a clip; recorded from loop()

// /snap: answers with a frame at the clip size, then (from loop(), once the request is
// done) records SNAP_SECONDS and uploads it as <id>_<time>_snap.avi. Without an
// SD card, skips the clip while another is waiting to upload in memory: its
// buffer would be taken.
static bool sendSnap(WiFiClient& c) {
    // While a clip records, its size is already set and mustn't change midway.
    struct BigFrame {
        const bool on = !recording;
        BigFrame() { if (on) setFrameSize(CLIP_FRAMESIZE); }
        ~BigFrame() {
            if (!on) return;
            setFrameSize(IDLE_FRAMESIZE);
            resetCapture();
        }
    } big_frame;
    // The first frames after a size change come out several times too dark.
    for (const uint32_t t0 = millis(); big_frame.on && millis() - t0 < SNAP_SETTLE_MS;) {
        camera_fb_t* early = esp_camera_fb_get();
        if (!early) return false;
        esp_camera_fb_return(early);
    }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return false;
    const bool clip = haveSd() || !clipQueueHolding();
    c.printf("HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nCache-Control: no-store\r\n"
             "Content-Disposition: inline; filename=\"%s_snap.jpg\"\r\nX-Snap-Clip: %s\r\n"
             "Connection: close\r\nContent-Length: %u\r\n\r\n",
             device_id, clip ? "recording" : "skipped, a clip is waiting to upload", (unsigned)fb->len);
    for (size_t sent = 0; sent < fb->len && c.connected();) {
        size_t n = c.write(fb->buf + sent, min((size_t)4096, fb->len - sent));
        if (!n) break;
        sent += n;
    }
    esp_camera_fb_return(fb);
    Serial.printf("snap: sent a frame%s\n", clip ? ", recording a clip" : "; clip skipped, one is waiting to upload");
    if (clip) snap_due = true;
    return true;
}

void setup() {
    setCpuFrequencyMhz(160);  // the default 240 MHz runs warmer, for little gain here
    Serial.begin(115200);
    Serial.printf("\nesp32cam-ai boot, cpu %lu MHz, psram %lu KB\n", (unsigned long)getCpuFrequencyMhz(),
                  (unsigned long)(ESP.getPsramSize() >> 10));
    initDeviceId();
    Serial.printf("device id %s (%s), boot %lu, built %s %s\n", device_id, hostname, (unsigned long)boot_count,
                  __DATE__, __TIME__);
    wifiSetupBegin(hostname);

    if (!initSd()) {
        Serial.println("SD init failed: clips will be kept in memory until uploaded");
    } else {
        if (!SD_MMC.exists(SD_RECORDINGS_DIR)) {
            SD_MMC.mkdir(SD_RECORDINGS_DIR);
        }
        SD_MMC.mkdir(SD_PENDING_DIR);
    }
    // Every software restart (updates, saving a network) leaves the SD card idle
    // and powers the sensor down for a second on the way, so it starts the next
    // boot from reset. (E258's card stopped answering after an update restart
    // that caught it mid-recording.)
    esp_register_shutdown_handler([] {
        sdOff();
        cameraPowerDown();
        esp_rom_delay_us(1000 * 1000);
    });
    if (!initCamera()) {
        // Usually the sensor not answering on its bus. Carry on without it, so the
        // camera stays reachable over Wi-Fi: cameraWatchdog() retries it.
        Serial.println("camera init failed; retrying from the main loop");
    }
    last_good_frame = millis();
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
    webBegin(statusJson, sendSnap, [] { hardRestart("asked to from the web page"); });
    otaBegin(hostname, nullptr);

    // Shows the view after the camera is put up. Not after restarts (updates, the
    // camera watchdog), which would add a clip of nothing each time.
    if (esp_reset_reason() == ESP_RST_POWERON) {
        Serial.println("boot: recording startup clip");
        recordClip();
    }
}

void loop() {
    webPoll();
    otaPoll();

    if (snap_due) {
        snap_due = false;
        recordClip(false, SNAP_SECONDS * CLIP_FPS, "_snap");
        sendQueuedClip();
    }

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

    // Left at the clip size by a failed switch: the frames would be too big for
    // the ring and the next clip's lead-in. Retried every so often.
    static uint32_t last_size_try = 0;
    if (!idle_size_set && millis() - last_size_try >= 5000) {
        setFrameSize(IDLE_FRAMESIZE);
        last_size_try = millis();
    }

    camera_fb_t* fb = esp_camera_fb_get();
    cameraWatchdog(fb != nullptr);
    if (!fb) { delay(10); return; }

    static uint32_t last_heartbeat = 0;
    static uint32_t frame_count = 0;
    static int      peak_changed = 0;
    static int      damaged = 0;

    frame_count++;
    int changed = motion.update(fb);
    if (changed < 0) ++damaged;
    if (changed > peak_changed) peak_changed = changed;

    uint32_t now = millis();
    if (now - last_heartbeat >= 10000) {
        Serial.printf("status: %lu frames, peak changed %d/%d cells, %d damaged, heap %lu, ap clients %d\n",
                      (unsigned long)frame_count, peak_changed, motion.thresholdCells(), damaged,
                      (unsigned long)ESP.getFreeHeap(), extenderClients());
        extenderPoll();
        peak_changed = 0;
        damaged = 0;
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
// buffer + new frames, and queues it for upload. trailcam-review on the server
// does all the analysis.
static void recordClip(bool lead_in, int post_frames, const char* suffix) {
    // Back to the small size on every way out.
    struct IdleSize { ~IdleSize() { setFrameSize(IDLE_FRAMESIZE); recording = false; } } back_to_idle;
    recording = true;
    const bool big = setFrameSize(CLIP_FRAMESIZE);
    if (!big) setFrameSize(IDLE_FRAMESIZE);  // record at the small size, then
    const resolution_info_t& idle = resolution[IDLE_FRAMESIZE];
    const resolution_info_t& clip = resolution[big ? CLIP_FRAMESIZE : IDLE_FRAMESIZE];

    // The lead-in frames are smaller than the clip's. Each JPEG carries its own
    // size and ffmpeg (so trailcam-review) follows the change, as long as the AVI
    // header has the first frames' size: with a taller one it takes them for
    // interlaced half-frames. But a different shape is also a different view of
    // the scene, which would look like motion everywhere, so then no lead-in.
    const size_t pre = lead_in && idle.width * clip.height == idle.height * clip.width ? ring.size() : 0;
    const uint16_t avi_w = pre ? idle.width : clip.width;
    const uint16_t avi_h = pre ? idle.height : clip.height;

    char avi_path[64];
    makeClipPath(avi_path, sizeof(avi_path), suffix);
    Serial.printf("motion: recording %s\n", avi_path);

    AviWriter w;
    uint8_t* mem = nullptr;  // the clip, when there's no SD card
    if (haveSd()) {
        if (!w.begin(avi_path, avi_w, avi_h)) return;
    } else {
        size_t cap;
        mem = allocClipBuffer(cap);
        if (!w.begin(mem, cap, avi_w, avi_h)) {
            if (mem) heap_caps_free(mem);
            Serial.println("motion: no memory for a clip");
            resetCapture();
            return;
        }
    }
    bool full = false;

    // Pre-trigger frames are IDLE_FPS apart and an AVI has one frame rate, so
    // each is shown several times to make the lead-in play at the same speed as
    // the rest. The repeats are index entries only, so they cost no clip room.
    const uint32_t interval_ms = 1000 / CLIP_FPS;
    uint32_t repeat = 1;
    if (pre >= 2) {
        uint32_t gap = (ring.time(pre - 1) - ring.time(0)) / (pre - 1);
        repeat = max(1UL, (unsigned long)((gap + interval_ms / 2) / interval_ms));
    }

    uint32_t frames  = 0;
    uint32_t first_t = 0, last_t = 0;
    for (size_t i = 0; i < pre && !full; ++i) {
        if (!w.writeFrame(ring.data(i), ring.len(i))) { full = mem; break; }
        uint32_t written = 1;
        while (written < repeat && w.repeatFrame()) ++written;
        full = written < repeat && mem;
        if (!frames) first_t = ring.time(i);
        frames += written;
        last_t = ring.time(i);
    }
    int missed = 0, missed_in_row = 0;
    for (int i = 0; i < post_frames && !full; ++i) {
        if (frames) {
            while (millis() - last_t < interval_ms) {
                webPoll();  // between frames: a page costs a frame at most
                delay(1);
            }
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
    if (full) Serial.println("motion: memory buffer full, clip cut short");
    w.end(us_per_frame);

    if (!frames) {
        // Nothing to see: the camera gave no frames (see cameraWatchdog()).
        Serial.println("motion: no frames, clip dropped");
        if (mem) heap_caps_free(mem);
        else SD_MMC.remove(avi_path);
        resetCapture();
        return;
    }

    if (mem) {
        // Give back the room the clip didn't use.
        if (void* p = heap_caps_realloc(mem, w.size(), MALLOC_CAP_SPIRAM)) mem = (uint8_t*)p;
        Serial.printf("motion: clip is %u KB, in memory\n", (unsigned)(w.size() >> 10));
        clipQueueHold(mem, w.size(), strrchr(avi_path, '/') + 1);  // the queue frees it
    } else {
        // Queue it straight away, so a power cut from here on can't lose the upload.
        char queued[72];
        snprintf(queued, sizeof(queued), "%s%s", SD_PENDING_DIR, strrchr(avi_path, '/'));
        if (!SD_MMC.rename(avi_path, queued)) Serial.printf("motion: cannot queue %s\n", avi_path);
    }

    clipQueueNotify();
    sdPrune();
    resetCapture();
}
