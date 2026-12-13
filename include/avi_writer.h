#pragma once

#include <Arduino.h>
#include <FS.h>
#include <vector>

// Writes a minimal MJPEG-in-AVI file to the SD card, or into a buffer in memory
// when there's no card. Frames are JPEG payloads.
class AviWriter {
public:
    bool begin(const char* path, uint16_t width, uint16_t height);
    // Memory mode: writes into buf (cap bytes). writeFrame() returns false once
    // the next frame wouldn't fit with room to spare for the index.
    bool begin(uint8_t* buf, size_t cap, uint16_t width, uint16_t height);
    bool writeFrame(const uint8_t* jpeg, size_t len);
    // us_per_frame is the measured average frame interval; it sets the playback rate.
    bool end(uint32_t us_per_frame);
    // Bytes written, once end() has run (memory mode).
    size_t size() const { return size_; }

private:
    void put(const void* data, size_t len);
    void start(uint16_t width, uint16_t height);

    File file_;
    uint8_t* mem_ = nullptr;
    size_t cap_ = 0;
    size_t pos_ = 0;    // memory mode's write position
    size_t size_ = 0;
    bool open_ = false;
    uint32_t frame_count_ = 0;
    uint32_t movi_size_ = 0;
    std::vector<uint32_t> frame_sizes_;  // for the idx1 index
    uint16_t width_ = 0;
    uint16_t height_ = 0;
};
