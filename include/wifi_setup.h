#pragma once

#include <Arduino.h>

// Wi-Fi networks kept in flash (NVS), chosen on the board rather than compiled
// in: a setup access point with a captive portal when no known network
// connects, and a /wifi page while online. Also serves the camera's small web
// pages on port 80.

// Loads the saved networks. On the very first boot with this firmware, imports
// WIFI_CREDS from config.h if it defines any. Call once, before wifiConnect().
void wifiSetupBegin(const char* hostname);

bool wifiKnown();  // at least one network saved

// Scans, then joins the strongest known network it can hear, falling back to
// the others. apSta keeps a soft AP (the extender's) up while it connects.
bool wifiConnect(bool apSta);

// Runs the "<hostname>-setup" access point and captive portal, blocking.
// Saving a network restarts the board. With no networks known it waits for
// one; otherwise it returns once nobody has been connected for idle_ms.
void wifiRunPortal(uint32_t idle_ms);

// Web pages while online: "/" (status), "/status" (JSON from status_json),
// "/wifi" (add or forget networks). Call webPoll() often.
void webBegin(String (*status_json)());
void webPoll();
