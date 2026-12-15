#include "log_tee.h"
#undef Serial  // below, the real port is PORT

// Boards with only native USB (XIAO ESP32S3) have their console there.
#if ARDUINO_USB_CDC_ON_BOOT
#define PORT HWCDCSerial
#else
#define PORT Serial0
#endif

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>

#ifndef LOG_TEE_BYTES
#define LOG_TEE_BYTES (16 * 1024)
#endif

LogTee LogSerial;

static char*        g_buf  = nullptr;  // ring buffer in PSRAM
static size_t       g_head = 0;        // next write position
static size_t       g_used = 0;
static bool         g_lineStart = true;
static portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;

static void putRaw(const char* p, size_t n) {
    while (n--) {
        g_buf[g_head] = *p++;
        g_head = (g_head + 1) % LOG_TEE_BYTES;
        if (g_used < LOG_TEE_BYTES) g_used++;
    }
}

// Adds text to the buffer, starting each line with the uptime: "[  123.4] ".
static void capture(const char* p, size_t n) {
    if (!g_buf) return;
    char stamp[16];
    int  slen = snprintf(stamp, sizeof(stamp), "[%7.1f] ", millis() / 1000.0);
    portENTER_CRITICAL(&g_lock);
    for (size_t i = 0; i < n; i++) {
        char ch = p[i];
        if (ch == '\r') continue;
        if (g_lineStart) putRaw(stamp, slen);
        putRaw(&ch, 1);
        g_lineStart = ch == '\n';
    }
    portEXIT_CRITICAL(&g_lock);
}

// ESP-IDF log lines (driver errors such as SD or Wi-Fi) go to the buffer too.
// Formatted once into a small buffer and written out as is: this runs in system
// tasks with small stacks, and uses less stack than the default vprintf.
static int idfLog(const char* fmt, va_list args) {
    char line[192];
    int n = vsnprintf(line, sizeof(line), fmt, args);
    if (n <= 0) return n;
    size_t len = (size_t)n < sizeof(line) ? n : sizeof(line) - 1;
    if ((size_t)n >= sizeof(line)) line[len - 1] = '\n';  // truncated: still end the line
    capture(line, len);
    fwrite(line, 1, len, stdout);
    return n;
}

void LogTee::begin(unsigned long baud) {
    PORT.begin(baud);
#if ARDUINO_USB_CDC_ON_BOOT
    PORT.setTxTimeoutMs(0);  // never wait for a computer that isn't reading
#endif
    if (!g_buf) g_buf = (char*)heap_caps_malloc(LOG_TEE_BYTES, MALLOC_CAP_SPIRAM);
    if (!g_buf) PORT.println("log: no PSRAM for the log buffer; /log will be empty");
    esp_log_set_vprintf(idfLog);
}

size_t LogTee::write(uint8_t c) {
    capture((const char*)&c, 1);
    return PORT.write(c);
}

size_t LogTee::write(const uint8_t* buf, size_t len) {
    capture((const char*)buf, len);
    return PORT.write(buf, len);
}

size_t logTeeSize() { return g_used; }

void logTeeWriteTo(Print& out) {
    if (!g_buf) return;
    // Copy out in small pieces: the lock can't be held while the network writes.
    size_t start, used;
    portENTER_CRITICAL(&g_lock);
    used  = g_used;
    start = (g_head + LOG_TEE_BYTES - used) % LOG_TEE_BYTES;
    portEXIT_CRITICAL(&g_lock);
    char piece[512];
    for (size_t done = 0; done < used;) {
        size_t n = used - done < sizeof(piece) ? used - done : sizeof(piece);
        portENTER_CRITICAL(&g_lock);
        for (size_t i = 0; i < n; i++) piece[i] = g_buf[(start + done + i) % LOG_TEE_BYTES];
        portEXIT_CRITICAL(&g_lock);
        if (out.write((const uint8_t*)piece, n) != n) return;
        done += n;
    }
}
