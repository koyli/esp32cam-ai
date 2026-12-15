#include "motion_detect.h"
#include "jpeg_check.h"
#include <jpeg_decoder.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>

static constexpr uint8_t LUMA_STEP    = 16;
static constexpr uint8_t MIN_LUMA     = 10;  // frames below this mean are treated as dark/invalid
static constexpr uint8_t GLOBAL_SHIFT = 20;  // if mean luma shifts by more than this, likely auto-exposure

// Decodes a JPEG at 1/8 scale to RGB888 and averages its luma over the
// GW×GH grid. The RGB buffer is kept between calls (about 14 KB at VGA).
static bool decodeLumaGrid(const camera_fb_t* fb, uint8_t* grid) {
    constexpr int GW = MotionDetector::GW;
    constexpr int GH = MotionDetector::GH;

    static uint8_t* rgb     = nullptr;
    static size_t   rgb_cap = 0;
    size_t need = (size_t)((fb->width + 7) / 8) * ((fb->height + 7) / 8) * 3;
    if (need > rgb_cap) {
        free(rgb);
        rgb     = (uint8_t*)malloc(need);
        rgb_cap = rgb ? need : 0;
        if (!rgb) return false;
    }

    esp_jpeg_image_cfg_t cfg = {};
    cfg.indata      = fb->buf;
    cfg.indata_size = fb->len;
    cfg.outbuf      = rgb;
    cfg.outbuf_size = rgb_cap;
    cfg.out_format  = JPEG_IMAGE_FORMAT_RGB888;
    cfg.out_scale   = JPEG_IMAGE_SCALE_1_8;
    esp_jpeg_image_output_t img = {};
    if (esp_jpeg_decode(&cfg, &img) != ESP_OK || img.width == 0 || img.height == 0) return false;

    uint32_t sums[GW * GH]   = {};
    uint32_t counts[GW * GH] = {};
    for (int y = 0; y < img.height; ++y) {
        int row = y * GH / img.height;
        const uint8_t* p = rgb + (size_t)y * img.width * 3;
        for (int x = 0; x < img.width; ++x, p += 3) {
            uint8_t luma = (uint8_t)((77u * p[0] + 150u * p[1] + 29u * p[2]) >> 8);
            int cell = row * GW + x * GW / img.width;
            sums[cell] += luma;
            counts[cell]++;
        }
    }
    for (int i = 0; i < GW * GH; ++i) {
        grid[i] = counts[i] ? (uint8_t)(sums[i] / counts[i]) : 0;
    }
    return true;
}

// Whether cur differs from prev only by a near-constant brightness shift from some
// point down to the bottom, across the whole width, with nothing changed above.
// That is one damaged bit in a JPEG that otherwise decodes: each block's
// brightness is stored relative to the one before, so the error carries on to the
// end. Nothing in a scene changes like that. A shift down is smaller where the
// picture was already dark, so not every cell has to match.
static bool isShifted(const uint8_t* cur, const uint8_t* prev) {
    constexpr int GW = MotionDetector::GW;
    constexpr int N  = GW * MotionDetector::GH;
    constexpr int QUIET = 4, SPREAD = 8;

    int first = 0;
    while (first < N && abs((int)cur[first] - (int)prev[first]) <= QUIET) ++first;
    // The shift can start partway along a row, so judge from the next one.
    int from = (first / GW + 1) * GW;
    if (from >= N) from = N - GW;

    int16_t diff[N];
    int n = 0;
    for (int i = from; i < N; ++i) diff[n++] = (int)cur[i] - (int)prev[i];
    int16_t sorted[N];
    memcpy(sorted, diff, n * sizeof(diff[0]));
    std::nth_element(sorted, sorted + n / 2, sorted + n);
    const int median = sorted[n / 2];
    if (abs(median) <= SPREAD) return false;

    int close = 0;
    for (int i = 0; i < n; ++i) {
        if ((median > 0 ? diff[i] : -diff[i]) < QUIET) return false;
        if (abs(diff[i] - median) <= SPREAD) ++close;
    }
    return close * 10 >= n * 7;
}

MotionDetector::MotionDetector(uint8_t threshold_pct)
    : threshold_pct_(threshold_pct), has_prev_(false) {
    memset(prev_, 0, sizeof(prev_));
}

int MotionDetector::update(const camera_fb_t* fb) {
    uint8_t cur[GW * GH];
    if (!jpegIntact(fb->buf, fb->len) || !decodeLumaGrid(fb, cur)) return -1;

    // Compute mean luma of current frame.
    uint32_t cur_sum = 0;
    for (int i = 0; i < GW * GH; ++i) cur_sum += cur[i];
    uint8_t cur_mean = (uint8_t)(cur_sum / (GW * GH));

    // Reject dark frames, but compare the next one with them: at night the mean can
    // hover around MIN_LUMA, and the last brighter frame may be hours old.
    if (cur_mean < MIN_LUMA) {
        memcpy(prev_, cur, sizeof(cur));
        has_prev_ = true;
        skipped_shift_ = false;
        return 0;
    }

    if (!has_prev_) {
        memcpy(prev_, cur, sizeof(cur));
        has_prev_ = true;
        return 0;
    }

    // Reject global illumination shifts (auto-exposure jump).
    uint32_t prev_sum = 0;
    for (int i = 0; i < GW * GH; ++i) prev_sum += prev_[i];
    uint8_t prev_mean = (uint8_t)(prev_sum / (GW * GH));
    int global_shift = (int)cur_mean - (int)prev_mean;
    if (global_shift < 0) global_shift = -global_shift;
    if (global_shift > GLOBAL_SHIFT) {
        memcpy(prev_, cur, sizeof(cur));
        skipped_shift_ = false;
        return 0;
    }

    int changed = 0;
    for (int i = 0; i < GW * GH; ++i) {
        int diff = (int)cur[i] - (int)prev_[i];
        if (diff < 0) diff = -diff;
        if (diff > LUMA_STEP) changed++;
    }
    // Ignored once only, keeping prev_: if the next frame is the same, it's real.
    if (triggered(changed) && !skipped_shift_ && isShifted(cur, prev_)) {
        skipped_shift_ = true;
        return -1;
    }
    skipped_shift_ = false;
    memcpy(prev_, cur, sizeof(cur));
    return changed;
}

bool MotionDetector::triggered(int changed_cells) const {
    return changed_cells >= thresholdCells();
}
