#pragma once

// Keeps the last LOG_TEE_BYTES of log output in PSRAM, so http://<ip>/log shows
// what the camera has been doing without a serial cable. (Opening the serial
// port on the ESP32-CAM-MB programmer resets the camera or holds it in reset.)
//
// Force-included into the project's own sources (build_src_flags in
// platformio.ini): `Serial` there means LogSerial, which writes to the real
// serial port and the buffer. ESP-IDF's own log lines are captured too.

#ifdef __cplusplus
#include <Arduino.h>

class LogTee : public Print {
public:
    void begin(unsigned long baud);
    size_t write(uint8_t c) override;
    size_t write(const uint8_t* buf, size_t len) override;
};
extern LogTee LogSerial;

// Bytes held, and the held log, oldest first, written to out.
size_t logTeeSize();
void   logTeeWriteTo(Print& out);

#undef Serial  // the core defines it as Serial0
#define Serial LogSerial
#endif
