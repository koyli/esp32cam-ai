#pragma once

#include <Arduino.h>

// Firmware updates, two ways, both accepting only images signed with the key
// matching include/ota_public_key.h (see ota_sign.py):
//
// - Push (espota, port 3232): `pio run -e esp32cam-ota -t upload` from the LAN.
//   Enabled when config.h sets OTA_PASSWORD.
// - Pull: every OTA_CHECK_HOURS (and shortly after boot) the camera asks the
//   upload server for the latest published build (`pio run -t publish`) and
//   installs it if it differs from its own. Off when OTA_CHECK_HOURS is 0.
//
// A new build has to prove itself: it is marked good once it has Wi-Fi and has
// reached the upload server (or has run for 30 minutes with Wi-Fi). If it
// restarts before then, the bootloader goes back to the previous build, which
// then skips the bad one.
//
// Updates are taken only while the main loop is idle, not while recording,
// uploading or collecting from trail cameras.

bool otaEnabled();  // push

// Call once the Wi-Fi stack is up. on_start runs before a pushed image is
// received; use it to free memory (the TLS connection) for the signature check.
void otaBegin(const char* hostname, void (*on_start)());

// Call every loop: takes pushed updates, and marks a new build good.
void otaPoll();

// True when the upload server should be asked for an update.
bool otaPullDue();

// Makes otaPullDue() true now (the status page's "Check for update now").
void otaCheckSoon();

// Asks the upload server and installs a newer build (restarting into it).
void otaPull();

// True while a new build is on trial: restarting now would roll it back.
bool otaOnTrial();
// Short id of the running build (start of its ELF's SHA-256), for status.
const char* otaBuildId();
