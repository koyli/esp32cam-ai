#pragma once

#include <Arduino.h>
#include <FS.h>

// A finished clip's bytes: a file on the SD card, or a buffer in PSRAM when the
// camera has no card. The AI summary and the upload read through this, by
// offset, so they don't care which.
class ClipSource {
public:
    virtual ~ClipSource() = default;
    virtual size_t size() = 0;
    // Copies up to n bytes from offset; returns how many it copied.
    virtual size_t readAt(size_t offset, uint8_t* dst, size_t n) = 0;
};

class FileClipSource : public ClipSource {
public:
    explicit FileClipSource(File f) : f_(f) {}
    ~FileClipSource() override { if (f_) f_.close(); }
    bool ok() { return (bool)f_; }
    size_t size() override { return f_ ? f_.size() : 0; }
    size_t readAt(size_t offset, uint8_t* dst, size_t n) override {
        if (!f_ || !f_.seek(offset)) return 0;
        return f_.read(dst, n);
    }

private:
    File f_;
};

class MemClipSource : public ClipSource {
public:
    MemClipSource(const uint8_t* data, size_t len) : p_(data), n_(len) {}
    size_t size() override { return n_; }
    size_t readAt(size_t offset, uint8_t* dst, size_t n) override {
        if (offset >= n_) return 0;
        if (n > n_ - offset) n = n_ - offset;
        memcpy(dst, p_ + offset, n);
        return n;
    }

private:
    const uint8_t* p_;
    size_t n_;
};
