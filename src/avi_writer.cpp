#include "avi_writer.h"
#include <SD_MMC.h>

// Minimal MJPEG-in-AVI writer. Header sizes are patched on end().

namespace {
constexpr size_t HDR_SIZE = 224;        // bytes reserved before first frame
}

void AviWriter::put(const void* data, size_t len) {
    if (mem_) {
        if (pos_ + len > cap_) return;  // writeFrame() checks room first
        memcpy(mem_ + pos_, data, len);
        pos_ += len;
    } else {
        file_.write(static_cast<const uint8_t*>(data), len);
    }
}

void AviWriter::start(uint16_t w, uint16_t h) {
    width_ = w; height_ = h;
    frame_count_ = 0; movi_size_ = 0; size_ = 0;
    index_.clear();
    index_.reserve(256);
    open_ = true;

    // Reserve space for the header — finalised in end().
    uint8_t zeros[HDR_SIZE] = {0};
    put(zeros, HDR_SIZE);
    // 'movi' LIST marker is written as part of the header in end(); body starts here.
}

bool AviWriter::begin(const char* path, uint16_t w, uint16_t h) {
    file_ = SD_MMC.open(path, FILE_WRITE);
    if (!file_) return false;
    mem_ = nullptr;
    start(w, h);
    return true;
}

bool AviWriter::begin(uint8_t* buf, size_t cap, uint16_t w, uint16_t h) {
    if (!buf || cap < HDR_SIZE + 1024) return false;
    mem_ = buf; cap_ = cap; pos_ = 0;
    start(w, h);
    return true;
}

bool AviWriter::writeFrame(const uint8_t* jpeg, size_t len) {
    if (!open_) return false;
    // In memory, leave room for this frame and the whole idx1 index (8 bytes plus
    // 16 a frame), so end() always fits.
    if (mem_ && pos_ + 8 + len + 1 + 8 + 16 * (frame_count_ + 1) > cap_) return false;
    uint8_t chunk[8] = {'0','0','d','c', 0,0,0,0};
    chunk[4] = (uint8_t)(len & 0xff);
    chunk[5] = (uint8_t)((len >> 8) & 0xff);
    chunk[6] = (uint8_t)((len >> 16) & 0xff);
    chunk[7] = (uint8_t)((len >> 24) & 0xff);
    put(chunk, 8);
    put(jpeg, len);
    if (len & 1) { uint8_t pad = 0; put(&pad, 1); }
    // Offsets are relative to the 'movi' fourcc; the first chunk header follows it at 4.
    index_.push_back({4 + movi_size_, (uint32_t)len});
    movi_size_ += 8 + len + (len & 1);
    frame_count_++;
    return true;
}

bool AviWriter::repeatFrame() {
    if (!open_ || index_.empty()) return false;
    if (mem_ && pos_ + 8 + 16 * (frame_count_ + 1) > cap_) return false;
    index_.push_back(index_.back());
    frame_count_++;
    return true;
}

bool AviWriter::end(uint32_t us_per_frame) {
    if (!open_) return false;
    open_ = false;

    auto writeFourCC = [&](const char* s) { put(s, 4); };
    auto writeU32 = [&](uint32_t v) {
        uint8_t b[4] = { uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24) };
        put(b, 4);
    };
    auto writeU16 = [&](uint16_t v) {
        uint8_t b[2] = { uint8_t(v), uint8_t(v >> 8) };
        put(b, 2);
    };

    // idx1 index after the movi list. Players take the frames from it in order,
    // so a repeated frame is an entry pointing at an earlier chunk.
    writeFourCC("idx1");
    writeU32(16 * (uint32_t)index_.size());
    for (const IndexEntry& e : index_) {
        writeFourCC("00dc");
        writeU32(0x10);                   // AVIIF_KEYFRAME (every MJPEG frame is)
        writeU32(e.offset);
        writeU32(e.size);
    }
    index_.clear();
    index_.shrink_to_fit();

    const uint32_t file_size = mem_ ? pos_ : file_.position();
    size_ = file_size;
    if (mem_) {
        pos_ = 0;
    } else if (!file_.seek(0)) {
        file_.close();
        return false;
    }

    if (!us_per_frame) us_per_frame = 100000UL;
    const uint32_t suggested_buf     = 100000;
    const uint32_t max_bytes_per_sec = (uint32_t)((uint64_t)suggested_buf * 1000000UL / us_per_frame);

    // RIFF
    writeFourCC("RIFF");
    writeU32(file_size - 8);
    writeFourCC("AVI ");

    // LIST 'hdrl' — contains avih + LIST 'strl'.
    // 4 ('hdrl') + 64 (avih) + 124 (LIST strl) = 192
    writeFourCC("LIST");
    writeU32(192);
    writeFourCC("hdrl");

    // avih
    writeFourCC("avih"); writeU32(56);
    writeU32(us_per_frame);
    writeU32(max_bytes_per_sec);
    writeU32(0);                      // padding granularity
    writeU32(0x10);                   // flags: AVIF_HASINDEX
    writeU32(frame_count_);
    writeU32(0);                      // initial frames
    writeU32(1);                      // streams
    writeU32(suggested_buf);
    writeU32(width_);
    writeU32(height_);
    writeU32(0); writeU32(0); writeU32(0); writeU32(0);  // reserved[4]

    // LIST 'strl' — contains strh + strf.
    // 4 ('strl') + 64 (strh) + 48 (strf) = 116
    writeFourCC("LIST");
    writeU32(116);
    writeFourCC("strl");

    // strh
    writeFourCC("strh"); writeU32(56);
    writeFourCC("vids");
    writeFourCC("MJPG");
    writeU32(0);                      // flags
    writeU16(0);                      // priority
    writeU16(0);                      // language
    writeU32(0);                      // initial frames
    writeU32(us_per_frame);           // scale
    writeU32(1000000UL);              // rate -> fps = rate/scale
    writeU32(0);                      // start
    writeU32(frame_count_);           // length
    writeU32(suggested_buf);
    writeU32(0xFFFFFFFFUL);           // quality
    writeU32(0);                      // sample size
    writeU16(0); writeU16(0); writeU16(width_); writeU16(height_);  // rcFrame

    // strf (BITMAPINFOHEADER)
    writeFourCC("strf"); writeU32(40);
    writeU32(40);                     // biSize
    writeU32(width_);
    writeU32(height_);
    writeU16(1);                      // planes
    writeU16(24);                     // bit count
    writeFourCC("MJPG");              // compression
    writeU32(uint32_t(width_) * uint32_t(height_) * 3);
    writeU32(0); writeU32(0);         // pels per meter
    writeU32(0); writeU32(0);         // clr used / important

    // LIST 'movi' — header for the frame chunks that follow on disk.
    writeFourCC("LIST");
    writeU32(4 + movi_size_);
    writeFourCC("movi");

    if (!mem_) {
        file_.flush();
        file_.close();
    }
    return true;
}
