#pragma once

#include <esp_camera.h>

// Lightweight inter-frame motion check. Decodes each JPEG to a small luma
// grid and compares against the previous grid; returns true when the
// fraction of changed cells exceeds threshold_pct.
class MotionDetector {
public:
    static constexpr int GW = 16;
    static constexpr int GH = 12;

    explicit MotionDetector(uint8_t threshold_pct);
    // Returns number of changed cells, or -1 for a damaged frame, which is ignored.
    // Triggers motion when changed cells >= threshold.
    int update(const camera_fb_t* fb);
    bool triggered(int changed_cells) const;
    // Forget the previous frame; the next update() becomes the new baseline.
    void reset() { has_prev_ = false; skipped_shift_ = false; }
    int thresholdCells() const { return (GW * GH * threshold_pct_) / 100; }

private:
    uint8_t threshold_pct_;
    uint8_t prev_[GW * GH];
    bool has_prev_;
    bool skipped_shift_ = false;  // the last frame was ignored as a shifted one
};
