#include "ota.h"
#include "config.h"

#include <Arduino.h>

#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif

bool otaEnabled() { return sizeof(OTA_PASSWORD) > 1; }

#ifndef UPDATE_SIGN
#error "Build with -DUPDATE_SIGN (platformio.ini): OTA updates must be signature-checked"
#endif

#include <ArduinoOTA.h>
#include <Update.h>
#include "ota_public_key.h"

void otaBegin(const char* hostname, void (*on_start)()) {
    if (!otaEnabled()) {
        Serial.println("ota: off (set OTA_PASSWORD in config.h)");
        return;
    }
    // The password only gates who may try; the signature decides what runs.
    static UpdaterECDSAVerifier verifier(OTA_PUBLIC_KEY, OTA_PUBLIC_KEY_LEN, HASH_SHA256);
    Update.installSignature(&verifier);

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
    ArduinoOTA.setPassword(OTA_PASSWORD);
    // No mDNS: upload by IP address. It saves RAM next to TLS, and keeps one more
    // background DNS user out of the Wi-Fi drops (see stopTime() in main.cpp).
    ArduinoOTA.setMdnsEnabled(false);
    ArduinoOTA.begin();
    Serial.println("ota: listening on port 3232 (signed images only)");
}

void otaPoll() {
    if (otaEnabled()) ArduinoOTA.handle();
}
