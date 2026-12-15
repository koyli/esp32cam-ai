#include "jpeg_check.h"

namespace {

// Canonical Huffman table: for each code length, the first code and where its
// symbols start.
struct Huffman {
    const uint8_t* symbols = nullptr;
    uint16_t first[17];
    uint16_t start[17];
    uint8_t  count[17];
};

class BitReader {
public:
    BitReader(const uint8_t* p, const uint8_t* end) : p_(p), end_(end) {}

    // The next bit, or -1 at a marker or the end of the data.
    int nextBit() {
        if (!left_) {
            if (p_ >= end_) return -1;
            if (*p_ == 0xFF) {
                if (p_ + 1 >= end_ || p_[1] != 0) return -1;
                p_ += 2;
                byte_ = 0xFF;
            } else {
                byte_ = *p_++;
            }
            left_ = 8;
        }
        return (byte_ >> --left_) & 1;
    }

    bool skip(int n) {
        while (n--) if (nextBit() < 0) return false;
        return true;
    }

    // The next symbol, or -1 if the bits aren't one.
    int symbol(const Huffman& h) {
        int code = 0;
        for (int l = 1; l <= 16; ++l) {
            const int b = nextBit();
            if (b < 0) return -1;
            code = (code << 1) | b;
            const int i = code - h.first[l];
            if (i >= 0 && i < h.count[l]) return h.symbols[h.start[l] + i];
        }
        return -1;
    }

    bool atEndMarker() const { return p_ + 1 < end_ && p_[0] == 0xFF && p_[1] == 0xD9; }

private:
    const uint8_t* p_;
    const uint8_t* end_;
    uint8_t byte_ = 0;
    int     left_ = 0;
};

bool readBlock(BitReader& in, const Huffman& dc, const Huffman& ac) {
    int s = in.symbol(dc);
    if (s < 0 || s > 11 || !in.skip(s)) return false;
    for (int k = 1; k < 64; ++k) {
        s = in.symbol(ac);
        if (s < 0) return false;
        const int run = s >> 4, bits = s & 15;
        if (!bits && run != 15) return true;  // end of block
        k += run;
        if (k > 63 || !in.skip(bits)) return false;
    }
    return true;
}

}  // namespace

bool jpegIntact(const uint8_t* d, size_t len) {
    Huffman tables[2][2];  // [DC, AC][id]
    struct { uint8_t id, blocks, dc, ac; } comp[3] = {};
    int ncomp = 0, mcus = 0;

    size_t i = 2;
    bool scan = false;
    while (!scan) {
        if (i + 4 > len || d[i] != 0xFF) return false;
        const uint8_t marker = d[i + 1];
        const size_t  size   = (d[i + 2] << 8) | d[i + 3];
        if (size < 2 || i + 2 + size > len) return false;
        const uint8_t* s   = d + i + 4;
        const uint8_t* end = d + i + 2 + size;
        if (marker == 0xC0) {
            if (size < 8) return false;
            const int h = (s[1] << 8) | s[2], w = (s[3] << 8) | s[4];
            ncomp = s[5];
            if (ncomp < 1 || ncomp > 3 || s + 6 + 3 * ncomp > end) return false;
            int hmax = 1, vmax = 1;
            for (int c = 0; c < ncomp; ++c) {
                const int ch = s[7 + 3 * c] >> 4, cv = s[7 + 3 * c] & 15;
                if (ch < 1 || ch > 4 || cv < 1 || cv > 4) return false;
                comp[c].id     = s[6 + 3 * c];
                comp[c].blocks = ch * cv;
                if (ch > hmax) hmax = ch;
                if (cv > vmax) vmax = cv;
            }
            mcus = ((w + 8 * hmax - 1) / (8 * hmax)) * ((h + 8 * vmax - 1) / (8 * vmax));
        } else if (marker == 0xC4) {
            while (s + 17 <= end) {
                if ((s[0] & 0xEE) != 0) return false;
                Huffman& t = tables[s[0] >> 4][s[0] & 1];
                int code = 0, total = 0;
                for (int l = 1; l <= 16; ++l) {
                    t.count[l] = s[l];
                    t.first[l] = code;
                    t.start[l] = total;
                    code = (code + s[l]) << 1;
                    total += s[l];
                }
                t.symbols = s + 17;
                s += 17 + total;
                if (s > end) return false;
            }
        } else if (marker == 0xC1 || marker == 0xC2 || (marker == 0xDD && size >= 4 && (s[0] || s[1]))) {
            return true;  // not baseline, or with restart markers: can't judge it
        } else if (marker == 0xDA) {
            if (!ncomp || s + 1 + 2 * ncomp > end || s[0] != ncomp) return false;
            for (int c = 0; c < ncomp; ++c) {
                if (s[1 + 2 * c] != comp[c].id) return false;
                comp[c].dc = (s[2 + 2 * c] >> 4) & 1;
                comp[c].ac = s[2 + 2 * c] & 1;
                if (!tables[0][comp[c].dc].symbols || !tables[1][comp[c].ac].symbols) return false;
            }
            scan = true;
        }
        i += 2 + size;
    }
    if (!mcus) return false;

    BitReader in(d + i, d + len);
    for (int m = 0; m < mcus; ++m)
        for (int c = 0; c < ncomp; ++c)
            for (int b = 0; b < comp[c].blocks; ++b)
                if (!readBlock(in, tables[0][comp[c].dc], tables[1][comp[c].ac])) return false;
    return in.atEndMarker();
}
