#include "camera_name.h"

#include <Preferences.h>

static String g_name;
static bool   g_loaded = false;

const String& cameraName() {
    if (!g_loaded) {
        Preferences p;
        if (p.begin("camera", true)) {
            g_name = p.getString("name", "");
            p.end();
        }
        g_loaded = true;
    }
    return g_name;
}

static bool allowed(const String& n) {
    if (n.length() > kCameraNameMax) return false;
    for (size_t i = 0; i < n.length(); i++) {
        char c = n[i];
        bool ok = isalnum((unsigned char)c) || c == '_' || (i > 0 && (c == ' ' || c == '.' || c == '-'));
        if (!ok) return false;
    }
    return true;
}

bool setCameraName(const String& name) {
    String n = name;
    n.trim();
    if (!allowed(n)) return false;
    Preferences p;
    if (!p.begin("camera", false)) return false;
    p.putString("name", n);
    p.end();
    g_name = n;
    g_loaded = true;
    Serial.printf("camera: named \"%s\"\n", n.c_str());
    return true;
}
