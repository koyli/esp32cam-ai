#include "ota.h"
#include "config.h"
#include "ca_certs.h"

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_app_desc.h>
#include <esp_timer.h>

#ifndef UPDATE_SIGN
#error "Build with -DUPDATE_SIGN (platformio.ini): OTA updates must be signature-checked"
#endif

#include <ArduinoOTA.h>
#include <Update.h>
#include "ota_public_key.h"

#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif
#ifndef OTA_CHECK_HOURS
#define OTA_CHECK_HOURS 6
#endif

// Which published build this camera follows: one per PlatformIO environment.
#if defined(CAMERA_MODEL_XIAO_ESP32S3)
#define OTA_VARIANT "xiao-esp32s3"
#elif defined(TRAILCAM_BUILD)
#define OTA_VARIANT "esp32cam-trailcam"
#else
#define OTA_VARIANT "esp32cam"
#endif

static constexpr int64_t kFirstCheckUs = 60LL * 1000000;        // after boot: let the startup clip go first
static constexpr int64_t kRetryUs      = 30LL * 60 * 1000000;   // after a network failure
static constexpr int64_t kIntervalUs   = (int64_t)OTA_CHECK_HOURS * 3600 * 1000000;
static constexpr uint32_t kTrustAfterMs = 30UL * 60 * 1000;     // good without the server, if it stays up this long

static char    g_buildId[65];      // hex SHA-256 of this build's ELF
static bool    g_pending = false;  // new build, not yet marked good
static bool    g_serverOk = false; // the upload server answered a check
static int64_t g_nextCheckUs = kFirstCheckUs;

bool otaEnabled() { return sizeof(OTA_PASSWORD) > 1; }
static bool pullEnabled() { return OTA_CHECK_HOURS > 0; }
const char* otaBuildId() {
    static char shortId[13];
    strlcpy(shortId, g_buildId, sizeof(shortId));
    return shortId;
}

// The core marks a new build good at startup unless told to wait: we decide in otaPoll().
extern "C" bool verifyRollbackLater() { return true; }

// ---------- builds that failed ----------
// One remembered: the last published build that wouldn't install or was rolled
// back. Publishing another build replaces it on the server, and that one is tried.
static String badBuild() {
    Preferences p;
    if (!p.begin("ota", true)) return String();
    String s = p.getString("bad", "");
    p.end();
    return s;
}

static void rememberBad(const String& id) {
    if (badBuild() == id) return;
    Preferences p;
    p.begin("ota", false);
    p.putString("bad", id);
    p.end();
    Serial.printf("ota: won't install build %.12s again\n", id.c_str());
}

static void hex(const uint8_t* b, size_t n, char* out) {
    for (size_t i = 0; i < n; i++) sprintf(out + 2 * i, "%02x", b[i]);
}

static void checkStartup() {
    hex(esp_app_get_description()->app_elf_sha256, 32, g_buildId);

    esp_ota_img_states_t state;
    if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        g_pending = true;
        Serial.println("ota: new build, on trial until it reaches Wi-Fi and the server");
    }

    // A build the bootloader gave up on: don't fetch it again.
    const esp_partition_t* invalid = esp_ota_get_last_invalid_partition();
    esp_app_desc_t desc;
    if (invalid && esp_ota_get_partition_description(invalid, &desc) == ESP_OK) {
        char id[65];
        hex(desc.app_elf_sha256, 32, id);
        if (strcmp(id, g_buildId) != 0) {
            Serial.printf("ota: build %.12s was rolled back\n", id);
            rememberBad(id);
        }
    }
}

// ---------- push (espota) ----------
void otaBegin(const char* hostname, void (*on_start)()) {
    checkStartup();
    Serial.printf("ota: build %s (%s)\n", otaBuildId(), OTA_VARIANT);

    // The signature decides what runs, for pushed and pulled images alike.
    static UpdaterECDSAVerifier verifier(OTA_PUBLIC_KEY, OTA_PUBLIC_KEY_LEN, HASH_SHA256);
    Update.installSignature(&verifier);

    if (!otaEnabled()) {
        Serial.println("ota: push off (set OTA_PASSWORD in config.h)");
        return;
    }
    static void (*start_cb)() = nullptr;
    start_cb = on_start;
    ArduinoOTA.onStart([]() {
        Serial.println("ota: receiving update");
        if (start_cb) start_cb();
    });
    ArduinoOTA.onEnd([]() { Serial.println("ota: update accepted, restarting"); });
    ArduinoOTA.onError([](ota_error_t e) {
        Serial.printf("ota: update failed: error %u (%s)\n", (unsigned)e, Update.errorString());
    });
    ArduinoOTA.setHostname(hostname);
    ArduinoOTA.setPassword(OTA_PASSWORD);  // only gates who may try
    // No mDNS: upload by IP address. It saves RAM next to TLS, and keeps one more
    // background DNS user out of the Wi-Fi drops (see stopTime() in main.cpp).
    ArduinoOTA.setMdnsEnabled(false);
    ArduinoOTA.begin();
    Serial.println("ota: listening on port 3232 (signed images only)");
}

void otaPoll() {
    if (otaEnabled()) ArduinoOTA.handle();

    if (g_pending && millis() > 60000 && WiFi.status() == WL_CONNECTED &&
        (g_serverOk || !pullEnabled() || millis() > kTrustAfterMs)) {
        esp_ota_mark_app_valid_cancel_rollback();
        g_pending = false;
        Serial.println("ota: new build marked good");
    }
}

// ---------- pull (upload server) ----------
bool otaPullDue() { return pullEnabled() && esp_timer_get_time() >= g_nextCheckUs; }
void otaCheckSoon() { g_nextCheckUs = 0; }

// Sends a GET to the upload server and reads the reply's headers. Returns the
// HTTP status, or -1 if it couldn't connect; len is the body's length.
static int httpGet(WiFiClientSecure& tls, const String& path, size_t& len) {
    configureTls(tls, UPLOAD_CA_CERT);
    tls.setTimeout(20000);
    tls.setHandshakeTimeout(20);  // seconds; the 120 s default would stop motion detection for too long
    if (!tls.connect(UPLOAD_HOST, UPLOAD_PORT)) return -1;
    // HTTP/1.0: no chunked replies.
    tls.printf("GET %s HTTP/1.0\r\nHost: %s\r\nX-Upload-Token: %s\r\n\r\n", path.c_str(), UPLOAD_HOST, UPLOAD_TOKEN);
    String status = tls.readStringUntil('\n');
    int code = status.length() >= 12 ? status.substring(9, 12).toInt() : 0;
    len = 0;
    for (;;) {
        String h = tls.readStringUntil('\n');
        if (h.length() <= 1) break;
        if (h.substring(0, 15).equalsIgnoreCase("Content-Length:")) len = h.substring(15).toInt();
    }
    return code;
}

void otaPull() {
    g_nextCheckUs = esp_timer_get_time() + kIntervalUs;
    if (WiFi.status() != WL_CONNECTED) {
        g_nextCheckUs = esp_timer_get_time() + kRetryUs;
        return;
    }

    String latest;
    {
        WiFiClientSecure tls;
        size_t len;
        int code = httpGet(tls, "/firmware/" OTA_VARIANT "/latest", len);
        if (code == 200) latest = tls.readStringUntil('\n');
        tls.stop();
        if (code == 404) {
            g_serverOk = true;
            Serial.println("ota: nothing published for " OTA_VARIANT);
            return;
        }
        if (code != 200) {
            Serial.printf("ota: update check failed (%d), retrying in 30 min\n", code);
            g_nextCheckUs = esp_timer_get_time() + kRetryUs;
            return;
        }
    }
    g_serverOk = true;
    latest.trim();
    if (latest.length() != 64) {
        Serial.printf("ota: odd 'latest' on the server: %s\n", latest.c_str());
        return;
    }
    if (latest == g_buildId) {
        Serial.println("ota: up to date");
        return;
    }
    if (latest == badBuild()) {
        Serial.printf("ota: published build %.12s failed before; waiting for another\n", latest.c_str());
        return;
    }

    Serial.printf("ota: downloading build %.12s\n", latest.c_str());
    WiFiClientSecure tls;
    size_t len;
    int code = httpGet(tls, "/firmware/" OTA_VARIANT "/" + latest + ".bin", len);
    if (code != 200 || len == 0) {
        tls.stop();
        Serial.printf("ota: download failed (%d), retrying in 30 min\n", code);
        g_nextCheckUs = esp_timer_get_time() + kRetryUs;
        return;
    }
    if (!Update.begin(len)) {
        tls.stop();
        Serial.printf("ota: can't start update: %s\n", Update.errorString());
        return;
    }

    auto* buf = (uint8_t*)malloc(4096);
    size_t got = 0;
    uint32_t lastData = millis();
    while (buf && got < len && millis() - lastData < 20000) {
        int n = tls.read(buf, min((size_t)4096, len - got));
        if (n <= 0) {
            if (!tls.connected() && !tls.available()) break;
            delay(5);
            continue;
        }
        if (Update.write(buf, n) != (size_t)n) break;
        got += n;
        lastData = millis();
    }
    free(buf);
    tls.stop();

    if (got != len) {
        Update.abort();
        Serial.printf("ota: download stopped at %u/%u bytes (%s), retrying in 30 min\n", (unsigned)got,
                      (unsigned)len, Update.hasError() ? Update.errorString() : "connection");
        g_nextCheckUs = esp_timer_get_time() + kRetryUs;
        return;
    }
    if (!Update.end()) {  // checks the signature
        Serial.printf("ota: update rejected: %s\n", Update.errorString());
        rememberBad(latest);
        return;
    }
    Serial.println("ota: update installed, restarting");
    delay(500);
    ESP.restart();
}

bool otaOnTrial() { return g_pending; }
