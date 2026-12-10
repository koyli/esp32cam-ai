#pragma once

// Signed over-the-air updates (espota, port 3232). Enabled when config.h sets
// OTA_PASSWORD; only images signed with the key matching include/ota_public_key.h
// are accepted (see ota_sign.py). Updates are taken only while the main loop is
// idle, not while recording, uploading or collecting from trail cameras.

bool otaEnabled();

// Call once the Wi-Fi stack is up. on_start runs before the image is received;
// use it to free memory (the TLS connection) for the signature check.
void otaBegin(const char* hostname, void (*on_start)());

void otaPoll();
